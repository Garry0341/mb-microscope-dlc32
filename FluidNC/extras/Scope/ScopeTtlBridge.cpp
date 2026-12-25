#include "ScopeTtlBridge.h"
#include "ScopeMotion.h"
#include "ScopePanel.h"
#include "Limit.h"
#include "Machine/Axes.h"
#include "Machine/Homing.h"
#include "Machine/MachineConfig.h"
#include "Machine/UserOutputs.h"
#include "MotionControl.h"
#include "Planner.h"
#include "Protocol.h"
#include "Stepper.h"
#include "System.h"
#include "Uart.h"
#include <algorithm>
#include <cmath>

namespace ScopeTtl {
namespace {

Uart* s_uart      = nullptr;
float s_lightDuty = 0.0f;

// 精准计算各轴不含 1-step slop 的配置软限位区间，供 M114 上报与越界校验
AxisLimits computeConfiguredLimits() {
    AxisLimits lim {};
    for (int i = 0; i < 3; ++i) {
        auto* axis = Axes::_axis[i];
        if (!axis) {
            lim.min_mm[i] = 0.0f;
            lim.max_mm[i] = 0.0f;
            continue;
        }
        auto* homing = axis->_homing;
        const float mpos   = homing ? homing->_mpos : 0.0f;
        const float travel = axis->_maxTravel;
        if (!homing || homing->_positiveDirection) {
            lim.min_mm[i] = mpos - travel;
            lim.max_mm[i] = mpos;
        } else {
            lim.min_mm[i] = mpos;
            lim.max_mm[i] = mpos + travel;
        }
    }
    return lim;
}

class FluidNcBackend final : public Backend {
public:
    void writeLine(const char* line) override {
        if (!s_uart || !line) {
            return;
        }
        s_uart->write(reinterpret_cast<const uint8_t*>(line), std::strlen(line));
    }

    void getPosition(float pos[3]) override {
        if (!config || Axes::_numberAxis < 3 || !Axes::_axis[0]) {
            pos[0] = pos[1] = pos[2] = 0.0f;
            return;
        }
        float* mpos = get_mpos();
        for (int i = 0; i < 3; ++i) {
            pos[i] = mpos[i];
        }
    }

    uint8_t getHomedMask() override {
        uint8_t mask = 0;
        for (int i = 0; i < 3; ++i) {
            if (scopeHomeAvailable(i) && Machine::Homing::axis_is_homed(static_cast<axis_t>(i))) {
                mask |= static_cast<uint8_t>(1u << i);
            }
        }
        return mask;
    }

    AxisLimits getLimits() override {
        return computeConfiguredLimits();
    }

    float getLight() override {
        if (config->_userOutputs && config->_userOutputs->hasAnalog(0)) {
            return config->_userOutputs->analogFraction(0);
        }
        return s_lightDuty;
    }

    void setLight(float duty) override {
        if (duty < 0.0f) duty = 0.0f;
        if (duty > 1.0f) duty = 1.0f;
        s_lightDuty = duty;
        if (config->_userOutputs && config->_userOutputs->hasAnalog(0)) {
            config->_userOutputs->setAnalogPercent(0, duty * 100.0f);
        }
    }

    bool isHardwareCritical() override {
        return state_is(State::Critical);
    }

    bool isMotionIdle() override {
        return (state_is(State::Idle) || (state_is(State::Alarm) && lastAlarm == ExecAlarm::Unhomed)) &&
               !plan_get_current_block() && !Scope::sweeping;
    }

    bool isStopComplete() override {
        if (isMotionIdle()) {
            return true;
        }
        return state_is(State::Hold) && sys.suspend().bit.holdComplete;
    }

    bool isHomingActive() override {
        return state_is(State::Homing);
    }

    bool validateMove(const float from[3], const float to[3], float feedMmMin) override {
        // 仅在启用了 XY 避让区且发生 XY 移动时走避让绕行校验
        if (Scope::zones.enabled() && (from[0] != to[0] || from[1] != to[1])) {
            if (std::fabs(from[2] - to[2]) < 1e-6f) {
                Scope::Route r;
                return Scope::route(r, from, to, feedMmMin);
            }
            return Scope::path(from, to);
        }
        return true;
    }

    EnqueueResult enqueueMove(const float from[3], const float to[3], float feedMmMin) override {
        if (Axes::motorsManuallyReleased()) {
            // 上电后未归零前可能处于释放态；G28 归零时已锁定，此处做防呆
            Axes::setManualRelease(false);
            Axes::set_disable(false, true);
        }
        // 若系统因其他未涉及轴未归零而处于 Unhomed Alarm，放行已归零轴的运动
        if (state_is(State::Alarm) && lastAlarm == ExecAlarm::Unhomed) {
            set_state(State::Idle);
        }

        const bool xyMoved = (from[0] != to[0] || from[1] != to[1]);
        Scope::Route route {};
        if (Scope::zones.enabled() && xyMoved && std::fabs(from[2] - to[2]) < 1e-6f) {
            if (!Scope::route(route, from, to, feedMmMin)) {
                return EnqueueResult::ZeroStepDone;
            }
        }

        const uint8_t needed = route.bend ? 2 : 1;
        if (plan_get_block_buffer_available() < needed) {
            return EnqueueResult::BufferFull;
        }

        plan_line_data_t pl_data {};
        pl_data.feed_rate        = feedMmMin;
        pl_data.limits_checked   = true;
        pl_data.route_cap        = route.cap;
        pl_data.ttl_axis_checked = 1;

        bool anyQueued = false;
        if (route.bend) {
            float mid[MAX_N_AXIS] = {};
            copyAxes(mid, from);
            mid[0] = route.via[0];
            mid[1] = route.via[1];
            pl_data.ttl_move_end = 0;
            anyQueued |= plan_buffer_line(mid, &pl_data);
            copyAxes(gc_state.position, mid);
        }

        float dst[MAX_N_AXIS] = {};
        copyAxes(dst, to);
        pl_data.ttl_move_end = 1;
        const bool tailQueued = plan_buffer_line(dst, &pl_data);
        copyAxes(gc_state.position, dst);
        if (tailQueued) {
            protocol_auto_cycle_start();
            return EnqueueResult::Queued;
        }
        if (anyQueued) {
            protocol_auto_cycle_start();
        }
        return EnqueueResult::ZeroStepDone;
    }

    bool startSingleAxisHome(int axis) override {
        if (axis < 0 || axis >= 3 || !scopeHomeAvailable(axis)) {
            return false;
        }
        // 若处于避让区启用态，保护单轴 X 归零
        if (axis == 0 && !Scope::canHome(1u)) {
            return false;
        }
        // 上电默认释放态时，G28 自动锁电机后开始归零
        if (Axes::motorsManuallyReleased()) {
            Axes::setManualRelease(false);
            Axes::set_disable(false, true);
        }
        if (state_is(State::Alarm)) {
            set_state(State::Idle);
        }
        Machine::Homing::run_cycles(static_cast<AxisMask>(1u << axis));
        return state_is(State::Homing);
    }

    void cancelHoming() override {
        Stepper::reset();
        plan_reset();
        plan_sync_position();
        gc_sync_position();
        sys.step_control = {};
        auto suspend     = sys.suspend();
        suspend.value    = 0;
        sys.set_suspend(suspend);
        // 保持已归零轴状态不变，清理状态回到 Idle
        Axes::set_homing_mode(Machine::Axes::homingMask, false);
        set_state(State::Idle);
    }

    void requestControlledStop() override {
        if (state_is(State::Cycle) || state_is(State::Jog)) {
            // 仅投递 FeedHold 事件，由主循环/realtime 非阻塞推进减速，避免在这里重入 suspend 死循环
            protocol_send_event(&feedHoldEvent);
        }
    }

    void finishCancelAndSync() override {
        if (state_is(State::Hold) || state_is(State::Cycle) || state_is(State::Jog)) {
            Stepper::reset();
            plan_reset();
            plan_sync_position();
            gc_sync_position();
            sys.step_control = {};
            auto suspend     = sys.suspend();
            suspend.value    = 0;
            sys.set_suspend(suspend);
            set_state(State::Idle);
        } else {
            plan_sync_position();
            gc_sync_position();
        }
    }

    void triggerEstop() override {
        Scope::cancelSweep();
        Stepper::stop_stepping();
        Stepper::reset();
        plan_reset();
        s_lightDuty = 0.0f;
        if (config->_userOutputs) {
            config->_userOutputs->all_off();
        }
        // 强制真失能：拉高 I2SO.0，绕开 idle_ms==255 保持使能逻辑
        Axes::setManualRelease(true);
        Axes::set_disable(true, true);
        Machine::Homing::set_all_axes_unhomed();
        sys.step_control = {};
        auto suspend     = sys.suspend();
        suspend.value    = 0;
        sys.set_suspend(suspend);
        lastAlarm = ExecAlarm::HardStop;
        set_state(State::Critical);
    }

    void clearEstop() override {
        // 仅解急停锁存：保持 homed=-、保持灯灭、不重启控制器
        Stepper::reset();
        plan_reset();
        plan_sync_position();
        gc_sync_position();
        sys.step_control = {};
        auto suspend     = sys.suspend();
        suspend.value    = 0;
        sys.set_suspend(suspend);
        lastAlarm = ExecAlarm::None;
        set_state(State::Idle);
    }

    void recoverFromHomingFailure() override {
        Stepper::reset();
        plan_reset();
        plan_sync_position();
        gc_sync_position();
        sys.step_control = {};
        lastAlarm        = ExecAlarm::None;
        set_state(State::Idle);
    }
};

// 延迟构造，避免在 C++ 全局静态初始化期（config/Axes 尚未建立）访问 get_mpos() 引发崩溃
Engine& engine() {
    static FluidNcBackend s_backend;
    static Engine         s_engine(s_backend);
    return s_engine;
}
bool s_ready = false;

}  // namespace

void begin() {
    if (state_is(State::ConfigAlarm) || config->_board != "MKS-DLC32 V2.2" || Axes::_numberAxis < 3) {
        return;
    }
    // 复用 YAML 中配置的 uart1:（勿再绑定 uart_channel1:，避免 FluidNC 日志杂音）
    Uart* u = config->_uarts[1];
    if (!u || !u->configured()) {
        log_info("ScopeTTL: uart1 not configured, bridge inactive");
        return;
    }
    s_uart      = u;
    s_lightDuty = 0.0f;
    engine().resetState();
    s_ready = true;
    log_info("ScopeTTL: protocol=1 active on uart1 (" << u->_baud << " 8N1)");
}

void poll() {
    if (!s_ready || !s_uart) {
        return;
    }
    auto& eng = engine();
    // 每次最多连续读取 64 字节，防止海量畸形字节流饿死步进准备循环
    int count = 0;
    while (count < 64 && s_uart->available() > 0) {
        int ch = s_uart->read();
        if (ch < 0) {
            break;
        }
        eng.feedByte(static_cast<uint8_t>(ch));
        ++count;
    }
    eng.tick();
}

void onMoveBlockFinished() {
    if (s_ready) {
        engine().onMoveBlockFinished();
    }
}

void onPlannerReset() {
    if (s_ready) {
        engine().onPlannerReset();
    }
}

void onCriticalAlarm() {
    if (s_ready) {
        engine().onCriticalAlarm();
    }
}

bool isEstop() {
    return s_ready && engine().isEstop();
}

}  // namespace ScopeTtl
