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

/* Include guard */
#ifndef ENCODER_HPP
#define ENCODER_HPP

/* The mbed library */
#include <mbed.h>
/* Header file for the task manager library, which  applies periodically the fun function of it's children*/
#include <utils/task.hpp>
#include <brain/globalsv.hpp>
#include <chrono>

namespace periodics
{
   /**
    * @brief Quadrature encoder on the centre shaft, read by two digital TCRT5000 modules.
    *
    * TIM1 counts every edge of both sensors in hardware: sensor A on D7 (PA_8), sensor B on D8 (PA_9).
    * With 2 white + 2 black strips and the sensors 45 degrees of shaft rotation apart, one shaft turn
    * gives 8 counts. While KL is 15 or 30 the running total is sent as "@encoder:<total>;;".
    */
    class CEncoder : public utils::CTask
    {
        public:
            /* Constructor */
            CEncoder(
                std::chrono::milliseconds   f_period,
                UnbufferedSerial&           f_serial
            );
            /* Destructor */
            ~CEncoder();
        private:
            /* Run method */
            virtual void        _run();

            UnbufferedSerial&   m_serial;
            /* Hardware timer in encoder mode */
            TIM_HandleTypeDef   m_timer;
            /* Timer value at the previous run */
            uint16_t            m_lastCount;
            /* Signed counts since start-up */
            int32_t             m_total;
    }; // class CEncoder
}; // namespace periodics

#endif // ENCODER_HPP
