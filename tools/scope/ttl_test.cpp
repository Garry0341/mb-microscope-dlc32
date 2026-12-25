// 独立主机端回归测试：覆盖 esp32-motion-controller-firmware-spec.md AC-01..AC-28
// 以及 Scope::Route 避让区全 0 模式与贴边不锁死修复。
#include "ScopeTtlBridge.h"
#include "ScopeMotion.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>

namespace {

struct SimMove {
    float to[3];
    int   ticksLeft;
};

struct MockBackend final : ScopeTtl::Backend {
    std::vector<std::string> out;
    float                    pos[3]      = { 0.0f, 0.0f, 0.0f };
    uint8_t                  homed       = 0;
    ScopeTtl::AxisLimits     limits      = { { 0.0f, 0.0f, 0.0f }, { 150.0f, 150.0f, 20.0f } };
    float                    light       = 0.0f;
    bool                     critical    = false;
    bool                     disabled    = true;
    bool                     homing      = false;
    int                      homingAxis  = -1;
    int                      homingTicks = 0;
    uint8_t                  failHomeMask = 0;
    std::vector<int>         homedHistory;
    std::deque<SimMove>      planner;
    bool                     holding     = false;
    int                      holdTicks   = 0;
    ScopeTtl::Engine*        engine      = nullptr;

    void writeLine(const char* line) override {
        std::string s(line);
        // AC-24: 严禁包含 \r，必须以 \n 结尾
        assert(s.find('\r') == std::string::npos);
        assert(!s.empty() && s.back() == '\n');
        out.push_back(s);
    }
    void getPosition(float p[3]) override {
        for (int i = 0; i < 3; ++i) p[i] = pos[i];
    }
    uint8_t getHomedMask() override { return homed; }
    ScopeTtl::AxisLimits getLimits() override { return limits; }
    float getLight() override { return light; }
    void setLight(float duty) override { light = duty; }
    bool isHardwareCritical() override { return critical; }
    bool isMotionIdle() override { return !homing && planner.empty() && !holding; }
    bool isStopComplete() override { return !homing && (planner.empty() || (holding && holdTicks == 0)); }
    bool isHomingActive() override { return homing; }
    bool validateMove(const float[3], const float[3], float) override { return true; }

    ScopeTtl::EnqueueResult enqueueMove(const float from[3], const float to[3], float) override {
        if (planner.size() >= 64) return ScopeTtl::EnqueueResult::BufferFull;
        if (std::fabs(from[0] - to[0]) < 1e-6f && std::fabs(from[1] - to[1]) < 1e-6f && std::fabs(from[2] - to[2]) < 1e-6f) {
            return ScopeTtl::EnqueueResult::ZeroStepDone;
        }
        disabled = false;
        SimMove m {};
        for (int i = 0; i < 3; ++i) m.to[i] = to[i];
        m.ticksLeft = 5;
        planner.push_back(m);
        return ScopeTtl::EnqueueResult::Queued;
    }
    bool startSingleAxisHome(int axis) override {
        disabled    = false;
        homing      = true;
        homingAxis  = axis;
        homingTicks = 3;
        return true;
    }
    void cancelHoming() override {
        homing     = false;
        homingAxis = -1;
    }
    void requestControlledStop() override {
        if (!planner.empty()) {
            holding   = true;
            holdTicks = 2;
        }
    }
    void finishCancelAndSync() override {
        planner.clear();
        holding   = false;
        holdTicks = 0;
    }
    void triggerEstop() override {
        critical = true;
        disabled = true;
        light    = 0.0f;
        homed    = 0;
        homing   = false;
        holding  = false;
        planner.clear();
    }
    void clearEstop() override {
        critical = false;
        // 保持 homed=0, light=0
    }
    void recoverFromHomingFailure() override {
        homing = false;
    }

    void stepSim() {
        if (homing) {
            if (--homingTicks <= 0) {
                homing = false;
                if ((failHomeMask & (1u << homingAxis)) == 0) {
                    homed |= static_cast<uint8_t>(1u << homingAxis);
                    pos[homingAxis] = (homingAxis == 1) ? limits.max_mm[1] : limits.min_mm[homingAxis];
                    homedHistory.push_back(homingAxis);
                }
                homingAxis = -1;
            }
        } else if (holding) {
            if (holdTicks > 0) --holdTicks;
        } else if (!planner.empty()) {
            auto& cur = planner.front();
            // 按比例逐步插值推进坐标，便于模拟运动中途 CANCEL
            for (int i = 0; i < 3; ++i) {
                pos[i] += (cur.to[i] - pos[i]) / static_cast<float>(cur.ticksLeft);
            }
            if (--cur.ticksLeft <= 0) {
                for (int i = 0; i < 3; ++i) pos[i] = cur.to[i];
                planner.pop_front();
                if (engine) engine->onMoveBlockFinished();
            }
        }
        if (engine) engine->tick();
    }

    void send(const std::string& line) {
        for (unsigned char c : line) engine->feedByte(c);
        engine->tick();
    }
    std::string popOut() {
        assert(!out.empty());
        std::string s = out.front();
        out.erase(out.begin());
        return s;
    }
};

static void testAvoidanceFixes() {
    // 1. 全 0 避让区允许正常直行，仍拦截越出外框
    Scope::Zones off { 0, 0, 0, 0 };
    assert(off.disabled());
    assert(off.valid(150, 150));
    Scope::Route r {};
    float        a[2] = { 5, 5 }, b[2] = { 145, 145 }, bad[2] = { -1, 10 };
    assert(r.solve(off, 150, 150, a, b, 0.0125f, 0.04f, 200.0f) && !r.bend && r.cap == 0);
    assert(!r.solve(off, 150, 150, a, bad, 0.0125f, 0.04f, 200.0f));

    // 2. 贴近禁区边沿（曾触发粘死 Bug 的位置）在开启输入整形（lag=0.08188s）下也能合法直线离开
    Scope::Zones z { 24, 18, 30, 40 };
    float        nearEdge[2] = { 10.0f, 18.013f };
    float        escape[2]   = { 10.0f, 100.0f };
    Scope::Route r2 {};
    assert(r2.solve(z, 150, 150, nearEdge, escape, 0.0125f, 0.08188f, 200.0f));
    assert(!r2.bend);

    // 3. 穿过禁区的路径仍正确产生单折点绕行
    float p1[2] = { 10.0f, 25.0f }, p2[2] = { 30.0f, 10.0f };
    Scope::Route r3 {};
    assert(r3.solve(z, 150, 150, p1, p2, 0.0125f, 0.04f, 20.0f));
    assert(r3.bend);
    assert(z.clear(150, 150, p1, r3.via, 0.0125f) && z.clear(150, 150, r3.via, p2, 0.0125f));
    std::printf("Avoidance zero-mode & edge-escape tests PASSED\n");
}

}  // namespace

int main() {
    testAvoidanceFixes();

    MockBackend      io;
    ScopeTtl::Engine eng(io);
    io.engine = &eng;

    // AC-01: M115 握手
    io.send("M115\n");
    assert(io.popOut() == "ok protocol=1 firmware=esp32-motion-v1.0.0 axes=xyz state=ready caps=cancel,g91,light queue_depth=32 max_line=256\n");

    // AC-02: M114 上电未归零
    io.send("M114\n");
    assert(io.popOut() == "ok x=0.000 y=0.000 z=0.000 homed=- xmin=0.000 xmax=150.000 ymin=0.000 ymax=150.000 zmin=0.000 zmax=20.000 light=0.000\n");

    // AC-03: 未归零拒绝运动
    io.send("G1 X10 F600\n");
    assert(io.popOut() == "error Must home axis first: X\n");
    assert(io.planner.empty());

    // AC-04: 单轴 G28 X
    io.send("G28 X\n");
    assert(io.out.empty());
    for (int i = 0; i < 4; ++i) io.stepSim();
    assert(io.popOut() == "ok\n");
    io.send("M114\n");
    assert(io.popOut().find("homed=x ") != std::string::npos);

    // 单轴已归零后允许移动 X，拒绝未归零的 Y
    io.send("G1 X10 F600\n");
    assert(io.popOut() == "ok\n");
    io.send("M400\n");
    for (int i = 0; i < 6; ++i) io.stepSim();
    assert(io.popOut() == "ok\n");
    io.send("G1 Y10 F600\n");
    assert(io.popOut() == "error Must home axis first: Y\n");

    // AC-07: 限位失败回 error Homing failed: Y 且保留已归零的 X
    io.failHomeMask = 2;
    io.send("G28 Y\n");
    for (int i = 0; i < 4; ++i) io.stepSim();
    assert(io.popOut() == "error Homing failed: Y\n");
    io.send("M114\n");
    assert(io.popOut().find("homed=x ") != std::string::npos);
    io.failHomeMask = 0;

    // AC-06: 无参 G28 全轴归零，强制验证顺序 Y(1) -> X(0) -> Z(2)
    io.homed = 0;
    io.homedHistory.clear();
    io.send("G28\n");
    for (int i = 0; i < 15; ++i) io.stepSim();
    assert(io.popOut() == "ok\n");
    assert(io.homedHistory.size() == 3);
    assert(io.homedHistory[0] == 1 && io.homedHistory[1] == 0 && io.homedHistory[2] == 2);
    io.send("M114\n");
    assert(io.popOut() == "ok x=0.000 y=150.000 z=0.000 homed=xyz xmin=0.000 xmax=150.000 ymin=0.000 ymax=150.000 zmin=0.000 zmax=20.000 light=0.000\n");

    // AC-08 & AC-09: G90 绝对 + G91 相对 + M400 + 未知 k=v 忽略(FR-23)
    io.send("G90\n");
    assert(io.popOut() == "ok\n");
    io.send("G1 X12.5 Y30 F600 tag=scan1\n");
    assert(io.popOut() == "ok\n");
    io.send("M400\n");
    for (int i = 0; i < 8; ++i) io.stepSim();
    assert(io.popOut() == "ok\n");
    io.send("M114\n");
    assert(io.popOut().find("ok x=12.500 y=30.000 z=0.000 ") == 0);

    io.send("G91\n");
    assert(io.popOut() == "ok\n");
    io.send("G1 X-2.5 F600\n");
    assert(io.popOut() == "ok\n");
    io.send("M400\n");
    for (int i = 0; i < 8; ++i) io.stepSim();
    assert(io.popOut() == "ok\n");
    io.send("G90\n");
    assert(io.popOut() == "ok\n");
    io.send("M114\n");
    assert(io.popOut().find("ok x=10.000 y=30.000 z=0.000 ") == 0);

    // AC-10: 软限位越界整体拒绝（含 G91 相对越界）
    io.send("G1 X200 Y40 F600\n");
    assert(io.popOut().find("error Move out of range:") == 0);
    assert(io.planner.empty());
    io.send("G91\n");
    assert(io.popOut() == "ok\n");
    io.send("G1 Z-5 F300\n");
    assert(io.popOut().find("error Move out of range:") == 0);
    io.send("G90\n");
    assert(io.popOut() == "ok\n");

    // AC-11 & AC-12: 队列连续入队 32 条全部 ok，第 33 条回 error Queue full
    for (int i = 0; i < 32; ++i) {
        char cmd[48];
        std::snprintf(cmd, sizeof(cmd), "G1 X%.3f F600\n", 10.0f + (i % 2 ? 1.0f : 2.0f));
        io.send(cmd);
        assert(io.popOut() == "ok\n");
    }
    io.send("G1 X15 F600\n");
    assert(io.popOut() == "error Queue full\n");

    // AC-13 & AC-14: M400 未决期间 CANCEL 抢占（先回 error Cancelled，停稳后再回 ok），随后 G91 接管
    io.send("M400\n");
    assert(io.out.empty());
    io.stepSim();
    io.send("CANCEL\n");
    assert(io.popOut() == "error Cancelled\n");
    for (int i = 0; i < 5; ++i) io.stepSim();
    assert(io.popOut() == "ok\n");
    assert(io.homed == 7 && !eng.isEstop() && io.planner.empty());

    // AC-14 模拟 Z 上升中被 CANCEL 抢占后立即相对下降
    io.send("G1 Z15 F600\n");
    assert(io.popOut() == "ok\n");
    io.send("M400\n");
    io.stepSim();
    io.stepSim();  // 走到约 z=6mm
    const float stoppedZ = io.pos[2];
    io.send("CANCEL\n");
    assert(io.popOut() == "error Cancelled\n");
    for (int i = 0; i < 5; ++i) io.stepSim();
    assert(io.popOut() == "ok\n");
    io.send("G91\n");
    assert(io.popOut() == "ok\n");
    io.send("G1 Z-2 F600\n");
    assert(io.popOut() == "ok\n");
    io.send("M400\n");
    for (int i = 0; i < 8; ++i) io.stepSim();
    assert(io.popOut() == "ok\n");
    io.send("G90\n");
    assert(io.popOut() == "ok\n");
    assert(std::fabs(io.pos[2] - (stoppedZ - 2.0f)) < 0.01f);

    // AC-18 & AC-19 & AC-20: LIGHT 设置、查询、越界与急停灭灯
    io.send("LIGHT 0.750\n");
    assert(io.popOut() == "ok\n");
    io.send("LIGHT?\n");
    assert(io.popOut() == "ok light=0.750\n");
    io.send("LIGHT 1.5\n");
    assert(io.popOut().find("error Invalid parameter:") == 0);
    io.send("LIGHT -0.1\n");
    assert(io.popOut().find("error Invalid parameter:") == 0);
    io.send("G1 X10\n");  // 缺 F
    assert(io.popOut().find("error Invalid parameter:") == 0);

    // AC-15, AC-16, AC-17, AC-19: M112 立即急停(真失能+灭灯+homed=-) -> 拦截 -> M999 解锁存
    io.send("G1 X50 F600\n");
    assert(io.popOut() == "ok\n");
    io.send("M112\n");
    assert(io.popOut() == "ok\n");
    assert(io.critical && io.disabled && io.light == 0.0f && io.homed == 0);
    io.send("M115\n");
    assert(io.popOut().find("state=estop") != std::string::npos);
    io.send("LIGHT?\n");
    assert(io.popOut() == "error Emergency stop active\n");  // 急停下仅允许 M115/M114/M112/M999
    io.send("G1 X10 F600\n");
    assert(io.popOut() == "error Emergency stop active\n");
    io.send("G28\n");
    assert(io.popOut() == "error Emergency stop active\n");
    io.send("LIGHT 0.5\n");
    assert(io.popOut() == "error Emergency stop active\n");
    io.send("M114\n");
    assert(io.popOut().find("homed=- ") != std::string::npos);

    io.send("M999\n");
    assert(io.popOut() == "ok\n");
    io.send("M115\n");
    assert(io.popOut().find("state=ready") != std::string::npos);
    io.send("LIGHT?\n");
    assert(io.popOut() == "ok light=0.000\n");
    io.send("G1 X10 F600\n");
    assert(io.popOut() == "error Must home axis first: X\n");

    // AC-21: 非 estop 态 M999 为 no-op
    io.send("M999\n");
    assert(io.popOut() == "ok\n");

    // AC-22: G0 / FOOBAR / M1000 均报 Unknown command
    io.send("G0 X10\n");
    assert(io.popOut().find("error Unknown command:") == 0);
    io.send("FOOBAR\n");
    assert(io.popOut().find("error Unknown command:") == 0);
    io.send("M1000\n");
    assert(io.popOut().find("error Unknown command:") == 0);

    // AC-23: 300 字节超长行丢弃并回 error Line too long，后续 M115 正常
    io.send(std::string(300, 'A') + "\n");
    assert(io.popOut() == "error Line too long\n");
    io.send("M115\n");
    assert(io.popOut().find("ok protocol=1") == 0);

    // AC-24: CRLF 兼容且回包无 \r
    io.send("M114\r\n");
    assert(io.popOut().find("ok x=") == 0);

    // AC-28: 空行与畸形控制字节不崩溃
    io.send("\n   \r\n\x01\x02\nM115\n");
    assert(io.popOut().find("error Unknown command:") == 0);
    assert(io.popOut().find("ok protocol=1") == 0);

    std::printf("ALL AC-01..AC-28 TTL protocol tests PASSED!\n");
    return 0;
}
