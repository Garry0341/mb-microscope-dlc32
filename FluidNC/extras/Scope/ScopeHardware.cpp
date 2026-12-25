#include "ScopePanel.h"
#include "ScopeTtlBridge.h"
#include <cstdint>
#include "Alarm.h"
#include "Limit.h"
#include "Machine/Homing.h"
#include "Machine/MachineConfig.h"
#include "Machine/UserOutputs.h"
#include "Module.h"
#include "MotionControl.h"
#include "Protocol.h"
#include "Serial.h"
#include "Stepper.h"
#include "System.h"

#include <TFT_eSPI.h>
#include <atomic>
#include <lvgl.h>

namespace {
    constexpr int width = 480;
    constexpr int height = 320;

    TFT_eSPI* screen = nullptr;
    lv_disp_buf_t buffer;
    lv_color_t pixels[width * 8];
    Pin buzzer;
    Pin backlight;
    uint32_t silenceAt = 0;
    bool panelReady = false;
    std::atomic<bool> commandPending { false };
    std::atomic<float> requestedJogAcceleration { 0 };
    std::atomic<unsigned> errorCode { 0 };
    std::atomic<unsigned> revision { 0 };

    class PanelChannel : public Channel {
    public:
        PanelChannel() : Channel("TS35-R") {}

        size_t write(uint8_t) override { return 1; }

        void ack(Error error) override {
            if (commandPending.load()) {
                errorCode.store(static_cast<unsigned>(error));
                revision.fetch_add(1);
            }
            clear_pending_ack();
            commandPending.store(false);
        }

        void flushRx() override {
            Channel::flushRx();
            commandPending.store(false);
        }
    };

    PanelChannel* panelChannel = nullptr;

    void flushDisplay(lv_disp_drv_t* display, const lv_area_t* area, lv_color_t* color) {
        const auto columns = area->x2 - area->x1 + 1;
        const auto rows = area->y2 - area->y1 + 1;
        screen->startWrite();
        screen->setAddrWindow(area->x1, area->y1, columns, rows);
        screen->pushColors(&color->full, columns * rows, true);
        screen->endWrite();
        backlight.on();
        lv_disp_flush_ready(display);
    }

    bool readTouch(lv_indev_drv_t*, lv_indev_data_t* data) {
        static lv_point_t last;
        uint16_t x, y;
        if (screen->getTouch(&x, &y)) {
            last.x = x;
            last.y = y;
            data->state = LV_INDEV_STATE_PR;
        } else {
            data->state = LV_INDEV_STATE_REL;
        }
        data->point = last;
        return false;
    }

    class ScopeModule final : public Module {
    public:
        using Module::Module;

        void init() override {
            if (state_is(State::ConfigAlarm) || config->_board != "MKS-DLC32 V2.2" || !config->_i2so ||
                Axes::_numberAxis < 3 || !Axes::_axis[0] || !Axes::_axis[1] || !Axes::_axis[2]) {
                return;
            }

            buzzer = Pin::create("i2so.7");
            buzzer.setAttr(Pin::Attr::Output);
            // LCD_EN is independent of the microscope lamp. Makerbase uses
            // opposite GPIO5 levels on its early and _003 assemblies.
            backlight = Pin::create(
#if defined(SCOPE_BACKLIGHT_HIGH)
                "gpio.5"
#else
                "gpio.5:low"
#endif
            );
            backlight.setAttr(Pin::Attr::Output);
            backlight.off();
            screen = new TFT_eSPI(height, width);
            screen->begin();
            screen->setRotation(1);
            // Same ADC orientation and usable range as Makerbase's rotation-1
            // touch conversion, expressed directly in landscape pixels.
            uint16_t calibration[] = { 300, 3600, 300, 3600, 2 };
            screen->setTouch(calibration);

            lv_init();
            lv_disp_buf_init(&buffer, pixels, nullptr, width * 8);

            lv_disp_drv_t display;
            lv_disp_drv_init(&display);
            display.hor_res = width;
            display.ver_res = height;
            display.flush_cb = flushDisplay;
            display.buffer = &buffer;
            lv_disp_drv_register(&display);

            lv_indev_drv_t touch;
            lv_indev_drv_init(&touch);
            touch.type = LV_INDEV_TYPE_POINTER;
            touch.read_cb = readTouch;
            lv_indev_drv_register(&touch);

            panelChannel = new PanelChannel();
            allChannels.registration(panelChannel);
            scopePanelInit();
            ScopeTtl::begin();
            panelReady = true;
            log_info("TS35-R: ST7796 + ADS7843, SPI on GPIO 18/19/23");
        }

        void poll() override {
            if (!panelReady) {
                return;
            }
            const uint32_t now = millis();
            if (silenceAt && static_cast<int32_t>(now - silenceAt) >= 0) {
                buzzer.off();
                silenceAt = 0;
            }
            static uint32_t last = 0;
            if (now - last >= 10) {
                last = now;
                scopePanelUpdate();
                lv_task_handler();
            }
        }
    };

    ModuleFactory::InstanceBuilder<ScopeModule> scopeModule("scope", true);
    const NoArgEvent panelStopEvent { []() { mc_critical(ExecAlarm::HardStop); } };
}

bool scopeQueue(const char* command, float jogAcceleration) {
    if (!panelChannel || commandPending.exchange(true)) {
        return false;
    }
    requestedJogAcceleration.store(jogAcceleration);
    panelChannel->push(std::string_view(command));
    panelChannel->push('\n');
    return true;
}

float scopeRequestedJogAcceleration(const Channel& channel) {
    return &channel == panelChannel ? requestedJogAcceleration.load() : 0;
}

bool scopeReleased() {
    return Axes::motorsManuallyReleased();
}

bool scopeStopped() {
    return state_is(State::Critical);
}

void scopeStop() {
    // 立刻停发步进脉冲，不等事件队列排队，再送 Critical 报警完成真失能与关灯
    Stepper::stop_stepping();
    protocol_send_event(&panelStopEvent);
}

void scopeClearStop() {
    // 直接投递实时复位事件，避免经由 Channel 字节流被阻塞或吞掉
    protocol_send_event(&rtResetEvent);
}

void scopeBeep() {
    buzzer.on();
    silenceAt = millis() + 28;
}

unsigned scopeAlarm() {
    if (state_is(State::Alarm) && lastAlarm == ExecAlarm::Unhomed) return 0;
    if (!state_is(State::Alarm) && !state_is(State::Critical)) {
        return 0;
    }
    return static_cast<unsigned>(lastAlarm);
}

unsigned scopeLastError() {
    return errorCode.exchange(0);
}

unsigned scopeRevision() {
    return revision.load();
}

bool scopeHomeAvailable(int axis) {
    return config->_start->_mustHome && bitnum_is_true(Axes::homingMask, axis) &&
           Axes::_axis[axis] && Axes::_axis[axis]->can_home();
}

unsigned scopeHomedAxes() {
    unsigned result = 0;
    for (axis_t axis = X_AXIS; axis <= Z_AXIS; ++axis) {
        if (scopeHomeAvailable(axis) && Machine::Homing::axis_is_homed(axis)) {
            result |= 1U << axis;
        }
    }
    return result;
}

bool scopeLampBound() {
    return config->_userOutputs->hasAnalog(0);
}

int scopeLampPercent() {
    return config->_userOutputs->analogPercent(0);
}

bool scopeSetLamp(int percent) {
    if (!scopeLampBound() || scopeStopped()) {
        return false;
    }
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    // 直接写 LEDC PWM 占空比，绕过 G-code 队列与 M68 阻塞同步，实现运动中/未归零均可非阻塞开关灯
    return config->_userOutputs->setAnalogPercent(0, static_cast<float>(percent));
}
