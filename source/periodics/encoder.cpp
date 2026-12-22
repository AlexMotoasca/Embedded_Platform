/**
 * Copyright (c) 2019, Bosch Engineering Center Cluj and BFMC organizers
 * All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:

 * 1. Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.

 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.

 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.

 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE
*/

#include <periodics/encoder.hpp>
#include "pinmap.h"
#include "PeripheralPins.h"

#define encoder_buffer_size 32
#define encoder_input_filter 15 // longest hardware filter, removes electrical spikes of a few microseconds

namespace periodics{
    /** \brief  Class constructor
     *
     *  It configures TIM1 (not used by the motor, servo, buzzer or mbed tickers) as a quadrature counter.
     *
     *  \param f_period       Period of the encoder report
     *  \param f_serial       Serial interface to the Raspberry Pi
     */
    CEncoder::CEncoder(
            std::chrono::milliseconds   f_period,
            UnbufferedSerial&           f_serial
        )
        : utils::CTask(f_period)
        , m_serial(f_serial)
        , m_timer()
        , m_lastCount(0)
        , m_total(0)
    {
        __HAL_RCC_TIM1_CLK_ENABLE();
        pin_function(PA_8, STM_PIN_DATA(STM_MODE_AF_PP, GPIO_PULLUP, GPIO_AF1_TIM1));
        pin_function(PA_9, STM_PIN_DATA(STM_MODE_AF_PP, GPIO_PULLUP, GPIO_AF1_TIM1));

        m_timer.Instance = TIM1;
        m_timer.Init.Prescaler = 0;
        m_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
        m_timer.Init.Period = 0xFFFF;
        m_timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV4;
        m_timer.Init.RepetitionCounter = 0;
        m_timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

        TIM_Encoder_InitTypeDef l_config = {};
        l_config.EncoderMode = TIM_ENCODERMODE_TI12;
        l_config.IC1Polarity = TIM_ICPOLARITY_RISING;
        l_config.IC1Selection = TIM_ICSELECTION_DIRECTTI;
        l_config.IC1Prescaler = TIM_ICPSC_DIV1;
        l_config.IC1Filter = encoder_input_filter;
        l_config.IC2Polarity = TIM_ICPOLARITY_RISING;
        l_config.IC2Selection = TIM_ICSELECTION_DIRECTTI;
        l_config.IC2Prescaler = TIM_ICPSC_DIV1;
        l_config.IC2Filter = encoder_input_filter;

        HAL_TIM_Encoder_Init(&m_timer, &l_config);
        HAL_TIM_Encoder_Start(&m_timer, TIM_CHANNEL_ALL);
    }

    /** @brief  CEncoder class destructor
     */
    CEncoder::~CEncoder()
    {
        HAL_TIM_Encoder_Stop(&m_timer, TIM_CHANNEL_ALL);
    };

    /** \brief  Periodically accumulates the hardware counts and reports the running total
     *
     *  A total (not a difference) is sent, so a lost message never loses distance.
     */
    void CEncoder::_run()
    {
        uint16_t l_count = (uint16_t)__HAL_TIM_GET_COUNTER(&m_timer);
        // The signed 16-bit difference stays correct when the timer wraps around
        m_total += (int16_t)(uint16_t)(l_count - m_lastCount);
        m_lastCount = l_count;

        if(uint8_globalsV_value_of_kl != 15 && uint8_globalsV_value_of_kl != 30) return;

        char buffer[encoder_buffer_size];
        snprintf(buffer, sizeof(buffer), "@encoder:%d;;\r\n", (int)m_total);
        m_serial.write(buffer, strlen(buffer));
    }

}; // namespace periodics
