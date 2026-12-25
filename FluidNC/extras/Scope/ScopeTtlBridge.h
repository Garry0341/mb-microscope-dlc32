#pragma once
// MaixCAM <-> ESP32 UART G-code 协议 v1 桥接模块
// 严格遵循 motion-uart-protocol.md 与 esp32-motion-controller-firmware-spec.md
// 核心协议状态机与底层硬件通过抽象接口解耦，便于主机侧完整回归 AC-01..AC-28。

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace ScopeTtl {

constexpr int      kProtocolVersion = 1;
constexpr size_t   kMaxLine         = 256;
constexpr unsigned kQueueDepth      = 32;
constexpr char     kFirmwareToken[] = "esp32-motion-v1.0.0";
constexpr char     kCaps[]          = "cancel,g91,light";

struct AxisLimits {
    float min_mm[3];
    float max_mm[3];
};

enum class EnqueueResult : uint8_t { Queued, ZeroStepDone, BufferFull };

// 底层运动与硬件抽象接口（ESP32 上对接 FluidNC，主机单测对接模拟器）
struct Backend {
    virtual ~Backend() = default;
    // 输出单行文本（已含末尾 \n，严禁含 \r）
    virtual void writeLine(const char* line) = 0;
    // 读取当前机器坐标、已归零位图(bit0=X,1=Y,2=Z)、三轴软限位、灯光占空比(0..1)
    virtual void getPosition(float pos[3]) = 0;
    virtual uint8_t getHomedMask() = 0;
    virtual AxisLimits getLimits() = 0;
    virtual float getLight() = 0;
    // 设置灯光线性占空比 [0..1]
    virtual void setLight(float duty) = 0;
    // 系统是否处于紧急停止/严重报警锁存态
    virtual bool isHardwareCritical() = 0;
    // 当前是否完全静止（规划器空且状态机空闲）
    virtual bool isMotionIdle() = 0;
    // 受控减速停机（CANCEL）是否已彻底停稳（含 Hold 且 holdComplete）
    virtual bool isStopComplete() = 0;
    // 当前是否在归零中
    virtual bool isHomingActive() = 0;
    // 检查目标直线是否满足软限位与避让区（不入队，仅做只读预检）
    virtual bool validateMove(const float from[3], const float to[3], float feedMmMin) = 0;
    // 将一条已通过校验的直线移动压入规划器（支持内部自动避让绕行；末尾块带 ttl_move_end 标记）
    virtual EnqueueResult enqueueMove(const float from[3], const float to[3], float feedMmMin) = 0;
    // 启动单个轴的归零（上层已按 Y -> X -> Z 排好安全顺序）
    virtual bool startSingleAxisHome(int axis) = 0;
    // 取消正在进行的归零（保留已成功轴的 homed 状态）
    virtual void cancelHoming() = 0;
    // 受控减速停止当前运动并准备清空队列（不锁存、不丢 homed）
    virtual void requestControlledStop() = 0;
    // 清空未执行运动队列并把规划器/解析器坐标同步到真实停止位置（不丢 homed）
    virtual void finishCancelAndSync() = 0;
    // 立即锁存急停：停脉冲、强制拉高 ENN 真失能、灭灯、清归零、置 Critical
    virtual void triggerEstop() = 0;
    // 清除急停锁存（不重启、不恢复归零、不恢复灯光）
    virtual void clearEstop() = 0;
    // 归零失败后清理控制器 Alarm 态，恢复就绪态以便继续响应后续指令
    virtual void recoverFromHomingFailure() = 0;
};

class Engine {
public:
    explicit Engine(Backend& backend) : _io(backend) { resetState(); }

    void resetState() {
        _lineLen        = 0;
        _dropping       = false;
        _relative       = false;
        _estop          = false;
        _pending        = Pending::None;
        _homeCount      = 0;
        _homeIndex      = 0;
        _homeRunning    = false;
        _homeCurAxis    = -1;
        _cancelDraining = false;
        _inFlight       = 0;
        _qHead          = 0;
        _qTail          = 0;
        _qCount         = 0;
        _io.getPosition(_plannedPos);
    }

    // 逐字节送入 UART 接收到的字符
    void feedByte(uint8_t byte) {
        if (byte == '\r') {
            return;  // 协议要求忽略 \r
        }
        if (byte == '\n') {
            if (_dropping) {
                _dropping = false;
                _lineLen  = 0;
                _io.writeLine("error Line too long\n");
                return;
            }
            _lineBuf[_lineLen] = '\0';
            _lineLen           = 0;
            handleLine(_lineBuf);
            return;
        }
        if (_dropping) {
            return;
        }
        if (_lineLen >= kMaxLine) {
            _dropping = true;
            _lineLen  = 0;
            return;
        }
        _lineBuf[_lineLen++] = static_cast<char>(byte);
    }

    // 主循环周期推进状态机（归零串联、M400 完成、CANCEL 停稳、本地队列投喂、硬件急停同步）
    void tick() {
        // 同步外部（触屏/硬限位）触发的严重急停
        if (!_estop && _io.isHardwareCritical()) {
            enterEstopLocal();
        }

        // CANCEL 减速停稳阶段
        if (_cancelDraining) {
            if (_io.isStopComplete()) {
                _cancelDraining = false;
                _io.finishCancelAndSync();
                _inFlight = 0;
                _qHead = _qTail = _qCount = 0;
                _io.getPosition(_plannedPos);
                _io.writeLine("ok\n");
            }
            return;
        }

        if (_estop) {
            return;
        }

        // 归零多轴串联状态机（严格按 Y -> X -> Z 逐轴执行）
        if (_pending == Pending::G28) {
            if (_homeRunning) {
                if (!_io.isHomingActive()) {
                    _homeRunning = false;
                    const uint8_t homed = _io.getHomedMask();
                    if ((homed & (1u << _homeCurAxis)) == 0) {
                        // 本轴找限位失败，保留之前已归零轴状态
                        const char axisCh = static_cast<char>('X' + _homeCurAxis);
                        _pending          = Pending::None;
                        _homeCount = _homeIndex = 0;
                        _homeCurAxis            = -1;
                        _io.recoverFromHomingFailure();
                        _io.getPosition(_plannedPos);
                        char resp[48];
                        std::snprintf(resp, sizeof(resp), "error Homing failed: %c\n", axisCh);
                        _io.writeLine(resp);
                        return;
                    }
                    // 本轴归零成功，推进下一轴
                    _homeIndex++;
                    if (_homeIndex >= _homeCount) {
                        _pending     = Pending::None;
                        _homeCount   = 0;
                        _homeIndex   = 0;
                        _homeCurAxis = -1;
                        _io.getPosition(_plannedPos);
                        _io.writeLine("ok\n");
                        return;
                    }
                    startNextHomeAxis();
                }
            }
            return;
        }

        // 把软件暂存队列持续投喂给底层规划器
        pumpMoves();

        // M400 等待所有已入队运动彻底完成
        if (_pending == Pending::M400) {
            if (_qCount == 0 && _inFlight == 0 && _io.isMotionIdle()) {
                _pending = Pending::None;
                _io.getPosition(_plannedPos);
                _io.writeLine("ok\n");
            }
        }
    }

    // 底层规划器每消化完一条 TTL G1 的末尾块时回调
    void onMoveBlockFinished() {
        if (_inFlight > 0) {
            --_inFlight;
        }
    }

    // 底层规划器重置（如外部复位）时清零在途计数
    void onPlannerReset() {
        _inFlight = 0;
        _qHead = _qTail = _qCount = 0;
    }

    // 外部触屏/硬限位触发急停时同步状态
    void onCriticalAlarm() {
        enterEstopLocal();
    }

    bool isEstop() const { return _estop; }
    unsigned queuedTotal() const { return _qCount + _inFlight; }

private:
    enum class Pending : uint8_t { None, M400, G28 };

    struct MoveItem {
        float from[3];
        float to[3];
        float feed;
    };

    static float cleanZero(float v) {
        return std::fabs(v) < 0.0005f ? 0.0f : v;
    }

    static bool isSpace(char c) {
        return c == ' ' || c == '\t';
    }

    // 严格解析十进制浮点数，不接受科学计数法以外的脏尾字符
    static bool parseFloatStrict(const char* s, float& out) {
        if (!s || !*s) {
            return false;
        }
        // 拒绝 nan/inf 与 16 进制 0x
        if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
            return false;
        }
        char* end = nullptr;
        float v   = std::strtof(s, &end);
        if (end == s || *end != '\0' || !std::isfinite(v)) {
            return false;
        }
        out = v;
        return true;
    }

    // 判断 token 是否是 add-only 未知 key=value 可选参数（FR-23 双向忽略）
    static bool isUnknownKV(const char* tok) {
        const char* eq = std::strchr(tok, '=');
        return eq != nullptr && eq > tok && eq[1] != '\0';
    }

    static void toUpperToken(char* dst, size_t dstSize, const char* src, size_t len) {
        size_t n = len < dstSize - 1 ? len : dstSize - 1;
        for (size_t i = 0; i < n; ++i) {
            char c = src[i];
            if (c >= 'a' && c <= 'z') {
                c = static_cast<char>(c - 'a' + 'A');
            }
            dst[i] = c;
        }
        dst[n] = '\0';
    }

    void enterEstopLocal() {
        _estop          = true;
        _pending        = Pending::None;
        _homeRunning    = false;
        _homeCount      = 0;
        _homeIndex      = 0;
        _homeCurAxis    = -1;
        _cancelDraining = false;
        _inFlight       = 0;
        _qHead = _qTail = _qCount = 0;
    }

    void startNextHomeAxis() {
        _homeCurAxis = _homeOrder[_homeIndex];
        if (!_io.startSingleAxisHome(_homeCurAxis)) {
            const char axisCh = static_cast<char>('X' + _homeCurAxis);
            _pending          = Pending::None;
            _homeRunning      = false;
            _homeCount = _homeIndex = 0;
            _homeCurAxis            = -1;
            _io.recoverFromHomingFailure();
            _io.getPosition(_plannedPos);
            char resp[48];
            std::snprintf(resp, sizeof(resp), "error Homing failed: %c\n", axisCh);
            _io.writeLine(resp);
            return;
        }
        _homeRunning = true;
    }

    void pumpMoves() {
        while (_qCount > 0) {
            const MoveItem&     m   = _queue[_qTail];
            const EnqueueResult res = _io.enqueueMove(m.from, m.to, m.feed);
            if (res == EnqueueResult::BufferFull) {
                break;  // 底层规划器暂时满，下一拍继续投喂
            }
            _qTail = (_qTail + 1) % kQueueDepth;
            --_qCount;
            if (res == EnqueueResult::Queued) {
                ++_inFlight;
            }
        }
    }

    void handleLine(const char* raw) {
        // 拆出 token（保留原始文本用于未知命令报错）
        const char* tokens[16];
        size_t      tokLens[16];
        int         ntok = 0;

        const char* p = raw;
        while (*p) {
            while (*p && isSpace(*p)) {
                ++p;
            }
            if (!*p) {
                break;
            }
            // 拒绝不可打印控制字节（按畸形输入处理）
            const char* start = p;
            while (*p && !isSpace(*p)) {
                if (static_cast<unsigned char>(*p) < 0x20 || static_cast<unsigned char>(*p) > 0x7E) {
                    _io.writeLine("error Unknown command: malformed\n");
                    return;
                }
                ++p;
            }
            if (ntok < 16) {
                tokens[ntok]  = start;
                tokLens[ntok] = static_cast<size_t>(p - start);
                ++ntok;
            } else {
                _io.writeLine("error Invalid parameter: too many tokens\n");
                return;
            }
        }

        // 空行静默忽略（满足 AC-28 不崩溃不污染后续命令）
        if (ntok == 0) {
            return;
        }

        char cmd[32];
        toUpperToken(cmd, sizeof(cmd), tokens[0], tokLens[0]);

        // 1. M112 唯一锁存急停：任何状态随时抢占，立即回 ok
        if (std::strcmp(cmd, "M112") == 0) {
            enterEstopLocal();
            _io.triggerEstop();
            _io.writeLine("ok\n");
            return;
        }

        // 2. M115 握手查询：任何状态可用
        if (std::strcmp(cmd, "M115") == 0) {
            if (_io.isHardwareCritical()) {
                enterEstopLocal();
            }
            char resp[192];
            std::snprintf(resp,
                          sizeof(resp),
                          "ok protocol=%d firmware=%s axes=xyz state=%s caps=%s queue_depth=%u max_line=%u\n",
                          kProtocolVersion,
                          kFirmwareToken,
                          _estop ? "estop" : "ready",
                          kCaps,
                          kQueueDepth,
                          static_cast<unsigned>(kMaxLine));
            _io.writeLine(resp);
            return;
        }

        // 3. M114 状态查询：任何状态可用，始终返回绝对坐标
        if (std::strcmp(cmd, "M114") == 0) {
            float pos[3] = { 0, 0, 0 };
            _io.getPosition(pos);
            const uint8_t    hm  = _io.getHomedMask();
            const AxisLimits lim = _io.getLimits();
            char             homedStr[5];
            int              hi = 0;
            if (hm & 1u) homedStr[hi++] = 'x';
            if (hm & 2u) homedStr[hi++] = 'y';
            if (hm & 4u) homedStr[hi++] = 'z';
            if (hi == 0) homedStr[hi++] = '-';
            homedStr[hi] = '\0';

            char resp[224];
            std::snprintf(resp,
                          sizeof(resp),
                          "ok x=%.3f y=%.3f z=%.3f homed=%s xmin=%.3f xmax=%.3f ymin=%.3f ymax=%.3f zmin=%.3f zmax=%.3f light=%.3f\n",
                          cleanZero(pos[0]),
                          cleanZero(pos[1]),
                          cleanZero(pos[2]),
                          homedStr,
                          cleanZero(lim.min_mm[0]),
                          cleanZero(lim.max_mm[0]),
                          cleanZero(lim.min_mm[1]),
                          cleanZero(lim.max_mm[1]),
                          cleanZero(lim.min_mm[2]),
                          cleanZero(lim.max_mm[2]),
                          cleanZero(_io.getLight()));
            _io.writeLine(resp);
            return;
        }

        // 4. M999 清除急停锁存：仅解 estop，不恢复 homed、不开灯、不重启；非 estop 为 no-op
        if (std::strcmp(cmd, "M999") == 0) {
            if (_estop || _io.isHardwareCritical()) {
                _estop = false;
                _io.clearEstop();
                _io.getPosition(_plannedPos);
            }
            _io.writeLine("ok\n");
            return;
        }

        // 急停锁存态拦截：除 M115 / M114 / M112 / M999 外一律报错
        if (_estop || _io.isHardwareCritical()) {
            enterEstopLocal();
            _io.writeLine("error Emergency stop active\n");
            return;
        }

        // 5. CANCEL 抢占取消：减速停止 + 清空未执行队列 + 保留 homed + 保持 ready
        if (std::strcmp(cmd, "CANCEL") == 0) {
            if (_pending != Pending::None) {
                const Pending prev = _pending;
                _pending           = Pending::None;
                if (prev == Pending::G28) {
                    _homeRunning = false;
                    _homeCount = _homeIndex = 0;
                    _homeCurAxis            = -1;
                    _io.cancelHoming();
                }
                // 先回被抢占的未决请求
                _io.writeLine("error Cancelled\n");
            }
            _qHead = _qTail = _qCount = 0;
            if (!_io.isMotionIdle()) {
                _io.requestControlledStop();
                _cancelDraining = true;
                // 停稳后在 tick() 里同步坐标并回 CANCEL 的 ok
                if (_io.isStopComplete()) {
                    _cancelDraining = false;
                    _io.finishCancelAndSync();
                    _inFlight = 0;
                    _io.getPosition(_plannedPos);
                    _io.writeLine("ok\n");
                }
            } else {
                _io.finishCancelAndSync();
                _inFlight = 0;
                _io.getPosition(_plannedPos);
                _io.writeLine("ok\n");
            }
            return;
        }

        // 6. LIGHT? 查询灯光占空比
        if (std::strcmp(cmd, "LIGHT?") == 0) {
            char resp[48];
            std::snprintf(resp, sizeof(resp), "ok light=%.3f\n", cleanZero(_io.getLight()));
            _io.writeLine(resp);
            return;
        }

        // 7. LIGHT <0..1> 设置灯光占空比
        if (std::strcmp(cmd, "LIGHT") == 0) {
            if (ntok < 2) {
                _io.writeLine("error Invalid parameter: missing light value\n");
                return;
            }
            char valStr[32];
            if (tokLens[1] >= sizeof(valStr)) {
                _io.writeLine("error Invalid parameter: light\n");
                return;
            }
            std::memcpy(valStr, tokens[1], tokLens[1]);
            valStr[tokLens[1]] = '\0';
            float duty         = 0.0f;
            if (!parseFloatStrict(valStr, duty) || duty < 0.0f || duty > 1.0f) {
                _io.writeLine("error Invalid parameter: light must be in 0..1\n");
                return;
            }
            // 多余 token 只允许未知 k=v（FR-23），否则报参数错误
            for (int i = 2; i < ntok; ++i) {
                char extra[64];
                if (tokLens[i] >= sizeof(extra)) {
                    _io.writeLine("error Invalid parameter: extra token\n");
                    return;
                }
                std::memcpy(extra, tokens[i], tokLens[i]);
                extra[tokLens[i]] = '\0';
                if (!isUnknownKV(extra)) {
                    _io.writeLine("error Invalid parameter: unexpected argument\n");
                    return;
                }
            }
            _io.setLight(duty);
            _io.writeLine("ok\n");
            return;
        }

        // 8. G90 / G91 绝对/相对坐标模式切换
        if (std::strcmp(cmd, "G90") == 0) {
            if (_pending == Pending::G28) {
                _io.writeLine("error Invalid parameter: homing in progress\n");
                return;
            }
            _relative = false;
            _io.writeLine("ok\n");
            return;
        }
        if (std::strcmp(cmd, "G91") == 0) {
            if (_pending == Pending::G28) {
                _io.writeLine("error Invalid parameter: homing in progress\n");
                return;
            }
            _relative = true;
            _io.writeLine("ok\n");
            return;
        }

        // 9. M400 等待运动队列排空
        if (std::strcmp(cmd, "M400") == 0) {
            if (_pending != Pending::None) {
                _io.writeLine("error Invalid parameter: busy\n");
                return;
            }
            pumpMoves();
            if (_qCount == 0 && _inFlight == 0 && _io.isMotionIdle()) {
                _io.getPosition(_plannedPos);
                _io.writeLine("ok\n");
            } else {
                _pending = Pending::M400;
            }
            return;
        }

        // 10. G28 归零（无参全轴或按轴子集，强制按 Y -> X -> Z 安全顺序执行）
        if (std::strcmp(cmd, "G28") == 0) {
            if (_pending != Pending::None || _qCount > 0 || _inFlight > 0 || !_io.isMotionIdle()) {
                _io.writeLine("error Invalid parameter: controller busy\n");
                return;
            }
            uint8_t reqMask = 0;
            for (int i = 1; i < ntok; ++i) {
                char arg[64];
                if (tokLens[i] >= sizeof(arg)) {
                    _io.writeLine("error Invalid parameter: axis\n");
                    return;
                }
                toUpperToken(arg, sizeof(arg), tokens[i], tokLens[i]);
                if (isUnknownKV(arg)) {
                    continue;
                }
                if (std::strcmp(arg, "X") == 0) {
                    reqMask |= 1u;
                } else if (std::strcmp(arg, "Y") == 0) {
                    reqMask |= 2u;
                } else if (std::strcmp(arg, "Z") == 0) {
                    reqMask |= 4u;
                } else {
                    _io.writeLine("error Invalid parameter: unknown axis in G28\n");
                    return;
                }
            }
            if (reqMask == 0) {
                reqMask = 7u;  // 无参归零全部 XYZ
            }
            // 安全顺序：强制先 Y（避开底角） -> 再 X -> 再 Z（最下端）
            _homeCount = 0;
            if (reqMask & 2u) _homeOrder[_homeCount++] = 1;
            if (reqMask & 1u) _homeOrder[_homeCount++] = 0;
            if (reqMask & 4u) _homeOrder[_homeCount++] = 2;
            _homeIndex = 0;
            _pending   = Pending::G28;
            startNextHomeAxis();
            return;
        }

        // 11. G1 直线插补移动
        if (std::strcmp(cmd, "G1") == 0) {
            if (_pending == Pending::G28) {
                _io.writeLine("error Invalid parameter: homing in progress\n");
                return;
            }
            bool  hasAxis[3] = { false, false, false };
            float axisVal[3] = { 0.0f, 0.0f, 0.0f };
            bool  hasFeed    = false;
            float feed       = 0.0f;

            for (int i = 1; i < ntok; ++i) {
                char tok[64];
                if (tokLens[i] >= sizeof(tok)) {
                    _io.writeLine("error Invalid parameter: token too long\n");
                    return;
                }
                std::memcpy(tok, tokens[i], tokLens[i]);
                tok[tokLens[i]] = '\0';
                if (isUnknownKV(tok)) {
                    continue;  // FR-23 忽略未知可选 k=v 参数
                }
                char head = tok[0];
                if (head >= 'a' && head <= 'z') {
                    head = static_cast<char>(head - 'a' + 'A');
                }
                float num = 0.0f;
                if (!parseFloatStrict(tok + 1, num)) {
                    _io.writeLine("error Invalid parameter: bad number in G1\n");
                    return;
                }
                if (head == 'X' || head == 'Y' || head == 'Z') {
                    int idx = head - 'X';
                    if (hasAxis[idx]) {
                        _io.writeLine("error Invalid parameter: duplicate axis\n");
                        return;
                    }
                    hasAxis[idx] = true;
                    axisVal[idx] = num;
                } else if (head == 'F') {
                    if (hasFeed) {
                        _io.writeLine("error Invalid parameter: duplicate F\n");
                        return;
                    }
                    hasFeed = true;
                    feed    = num;
                } else {
                    _io.writeLine("error Invalid parameter: unsupported word in G1\n");
                    return;
                }
            }

            if (!(hasAxis[0] || hasAxis[1] || hasAxis[2]) || !hasFeed || feed <= 0.0f) {
                _io.writeLine("error Invalid parameter: G1 requires axis and F>0\n");
                return;
            }

            // FR-10 逐轴归零校验：按 X -> Y -> Z 顺序报首个未归零轴
            const uint8_t hm = _io.getHomedMask();
            for (int i = 0; i < 3; ++i) {
                if (hasAxis[i] && (hm & (1u << i)) == 0) {
                    char resp[48];
                    std::snprintf(resp, sizeof(resp), "error Must home axis first: %c\n", static_cast<char>('X' + i));
                    _io.writeLine(resp);
                    return;
                }
            }

            // 若当前完全空闲且无在途指令，先与真实机器坐标对齐
            if (_qCount == 0 && _inFlight == 0 && _io.isMotionIdle()) {
                _io.getPosition(_plannedPos);
            }

            float target[3] = { _plannedPos[0], _plannedPos[1], _plannedPos[2] };
            for (int i = 0; i < 3; ++i) {
                if (hasAxis[i]) {
                    target[i] = _relative ? (_plannedPos[i] + axisVal[i]) : axisVal[i];
                }
            }

            // 软限位精确校验（先查三轴范围，再查避让区/运动学约束），校验失败整体拒绝
            const AxisLimits lim = _io.getLimits();
            for (int i = 0; i < 3; ++i) {
                if (!hasAxis[i]) {
                    continue;
                }
                if (target[i] < lim.min_mm[i] - 0.0005f || target[i] > lim.max_mm[i] + 0.0005f) {
                    char resp[96];
                    std::snprintf(resp,
                                  sizeof(resp),
                                  "error Move out of range: %c=%.3f [%.3f..%.3f]\n",
                                  static_cast<char>('X' + i),
                                  cleanZero(target[i]),
                                  cleanZero(lim.min_mm[i]),
                                  cleanZero(lim.max_mm[i]));
                    _io.writeLine(resp);
                    return;
                }
                // 落在 0.0005mm 浮点容差边上的贴边值夹紧到边界内
                if (target[i] < lim.min_mm[i]) target[i] = lim.min_mm[i];
                if (target[i] > lim.max_mm[i]) target[i] = lim.max_mm[i];
            }

            if (!_io.validateMove(_plannedPos, target, feed)) {
                char resp[96];
                std::snprintf(resp,
                              sizeof(resp),
                              "error Move out of range: X=%.3f Y=%.3f Z=%.3f\n",
                              cleanZero(target[0]),
                              cleanZero(target[1]),
                              cleanZero(target[2]));
                _io.writeLine(resp);
                return;
            }

            // FR-12 队列满 32 条回 error Queue full 且不入队
            if (_qCount + _inFlight >= kQueueDepth) {
                _io.writeLine("error Queue full\n");
                return;
            }

            // 零位移直达也按合法入队立刻回 ok
            const bool zeroMove = std::fabs(target[0] - _plannedPos[0]) < 1e-6f &&
                                  std::fabs(target[1] - _plannedPos[1]) < 1e-6f &&
                                  std::fabs(target[2] - _plannedPos[2]) < 1e-6f;
            if (!zeroMove) {
                MoveItem& slot = _queue[_qHead];
                for (int i = 0; i < 3; ++i) {
                    slot.from[i] = _plannedPos[i];
                    slot.to[i]   = target[i];
                }
                slot.feed = feed;
                _qHead    = (_qHead + 1) % kQueueDepth;
                ++_qCount;
                for (int i = 0; i < 3; ++i) {
                    _plannedPos[i] = target[i];
                }
                pumpMoves();
            }
            _io.writeLine("ok\n");
            return;
        }

        // 其余未列入协议的命令（含 G0 / M1000 / 未知字符）统一回 Unknown command
        char resp[80];
        std::snprintf(resp, sizeof(resp), "error Unknown command: %.*s\n", static_cast<int>(tokLens[0] > 32 ? 32 : tokLens[0]), tokens[0]);
        _io.writeLine(resp);
    }

    Backend& _io;
    char     _lineBuf[kMaxLine + 1] = {};
    size_t   _lineLen               = 0;
    bool     _dropping              = false;
    bool     _relative              = false;
    bool     _estop                 = false;
    Pending  _pending               = Pending::None;

    int      _homeOrder[3]          = {};
    int      _homeCount             = 0;
    int      _homeIndex             = 0;
    bool     _homeRunning           = false;
    int      _homeCurAxis           = -1;
    bool     _cancelDraining        = false;

    MoveItem _queue[kQueueDepth]    = {};
    unsigned _qHead                 = 0;
    unsigned _qTail                 = 0;
    unsigned _qCount                = 0;
    unsigned _inFlight              = 0;
    float    _plannedPos[3]         = { 0.0f, 0.0f, 0.0f };
};

// ESP32 FluidNC 运行期桥接入口
void begin();
void poll();
void onMoveBlockFinished();
void onPlannerReset();
void onCriticalAlarm();
bool isEstop();

}  // namespace ScopeTtl
