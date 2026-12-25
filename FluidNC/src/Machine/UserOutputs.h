// Copyright (c) 2021 -  Stefan de Bruijn
// Copyright (c) 2021 -  Mitch Bradley
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

#include "Configuration/Configurable.h"
#include "GCode.h"  // MaxUserDigitalPin MaxUserAnalogPin
#include <atomic>

namespace Machine {
    class UserOutputs : public Configuration::Configurable {
        std::atomic<uint32_t> _current_value[MaxUserAnalogPin] {};

    public:
        UserOutputs();

        Pin     _analogOutput[MaxUserAnalogPin];
        int32_t _analogFrequency[MaxUserAnalogPin];
        Pin     _digitalOutput[MaxUserDigitalPin];

        void init();
        void all_off();

        void group(Configuration::HandlerBase& handler) override;
        bool setDigital(size_t io_num, bool isOn);
        bool setAnalogPercent(size_t io_num, float percent);
        bool hasAnalog(size_t io_num) const { return _analogOutput[io_num].defined(); }
        int analogPercent(size_t io_num) const {
            if (!hasAnalog(io_num)) {
                return 0;
            }
            const auto maxDuty = _analogOutput[io_num].maxDuty();
            return maxDuty ? (_current_value[io_num].load() * 100ULL + maxDuty / 2) / maxDuty : 0;
        }
        float analogFraction(size_t io_num) const {
            if (!hasAnalog(io_num)) {
                return 0.0f;
            }
            const auto maxDuty = _analogOutput[io_num].maxDuty();
            return maxDuty ? static_cast<float>(_current_value[io_num].load()) / static_cast<float>(maxDuty) : 0.0f;
        }

        virtual ~UserOutputs();
    };
}
