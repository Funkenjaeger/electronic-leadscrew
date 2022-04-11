// Clough42 Electronic Leadscrew
// https://github.com/clough42/electronic-leadscrew
//
// MIT License
//
// Copyright (c) 2019 James Clough
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.


#include "Encoder.h"
#include "Configuration.h"


Encoder :: Encoder( void )
{
    this->previous = 0;
    this->rpm = 0;
}

void Encoder :: initHardware(void)
{
    EALLOW;

#ifdef ENCODER_USE_EQEP1
    GpioCtrlRegs.GPAPUD.bit.GPIO20 = 0;     // Enable pull-up on EQEP1A
    GpioCtrlRegs.GPAPUD.bit.GPIO21 = 0;     // Enable pull-up on EQEP1B
    GpioCtrlRegs.GPAPUD.bit.GPIO23 = 0;     // Enable pull-up on EQEP1I

    GpioCtrlRegs.GPAQSEL2.bit.GPIO20 = 0;   // Sync to SYSCLKOUT EQEP1A
    GpioCtrlRegs.GPAQSEL2.bit.GPIO21 = 0;   // Sync to SYSCLKOUT EQEP1B
    GpioCtrlRegs.GPAQSEL2.bit.GPIO23 = 0;   // Sync to SYSCLKOUT EQEP1I

    GpioCtrlRegs.GPAMUX2.bit.GPIO20 = 1;    // Configure GPIO20 as EQEP1A
    //GpioCtrlRegs.GPBGMUX1.bit.GPIO20 = 2;
    GpioCtrlRegs.GPAMUX2.bit.GPIO21 = 1;    // Configure GPIO21 as EQEP1B
    //GpioCtrlRegs.GPAGMUX1.bit.GPIO21 = 2;
    GpioCtrlRegs.GPAMUX2.bit.GPIO23 = 1;    // Configure GPIO23 as EQEP1I
    //GpioCtrlRegs.GPAGMUX2.bit.GPIO23 = 2;
#endif

#ifdef ENCODER_USE_EQEP2
    GpioCtrlRegs.GPBPUD.bit.GPIO54 = 0;     // Enable pull-up on EQEP2A
    GpioCtrlRegs.GPBPUD.bit.GPIO55 = 0;     // Enable pull-up on EQEP2B
    GpioCtrlRegs.GPBPUD.bit.GPIO56 = 0;     // Enable pull-up on EQEP2I

    GpioCtrlRegs.GPBQSEL2.bit.GPIO54 = 0;   // Sync to SYSCLKOUT EQEP2A
    GpioCtrlRegs.GPBQSEL2.bit.GPIO55 = 0;   // Sync to SYSCLKOUT EQEP2B
    GpioCtrlRegs.GPBQSEL2.bit.GPIO56 = 0;   // Sync to SYSCLKOUT EQEP2I

    GpioCtrlRegs.GPBMUX1.bit.GPIO54 = 2;    // Configure GPIO54 as EQEP2A
    //GpioCtrlRegs.GPAGMUX1.bit.GPIO14 = 2;
    GpioCtrlRegs.GPBMUX1.bit.GPIO55 = 2;    // Configure GPIO55 as EQEP2B
    //GpioCtrlRegs.GPAGMUX1.bit.GPIO15 = 2;
    GpioCtrlRegs.GPBMUX2.bit.GPIO56 = 2;    // Configure GPIO56 as EQEP2I
    //GpioCtrlRegs.GPAGMUX2.bit.GPIO26 = 0;
#endif

    EDIS;

    ENCODER_REGS.QDECCTL.bit.QSRC = 0;         // QEP quadrature count mode
    ENCODER_REGS.QDECCTL.bit.IGATE = 1;        // gate the index pin
    ENCODER_REGS.QDECCTL.bit.QAP = 1;          // invert A input
    ENCODER_REGS.QDECCTL.bit.QBP = 1;          // invert B input
    ENCODER_REGS.QDECCTL.bit.QIP = 1;          // invert index input
    ENCODER_REGS.QEPCTL.bit.FREE_SOFT = 2;     // unaffected by emulation suspend
    ENCODER_REGS.QEPCTL.bit.PCRM = 1;          // position count reset on maximum position
    ENCODER_REGS.QPOSMAX = _ENCODER_MAX_COUNT;  // Max position count

    ENCODER_REGS.QUPRD = CPU_CLOCK_HZ / RPM_CALC_RATE_HZ; // Unit Timer latch at RPM_CALC_RATE_HZ Hz
    ENCODER_REGS.QEPCTL.bit.UTE=1;             // Unit Timeout Enable
    ENCODER_REGS.QEPCTL.bit.QCLM=1;            // Latch on unit time out

    ENCODER_REGS.QEPCTL.bit.QPEN=1;            // QEP enable

}

Uint16 Encoder :: getRPM(void)
{
    if(ENCODER_REGS.QFLG.bit.UTO==1)       // If unit timeout (one 10Hz period)
    {
        Uint32 current = ENCODER_REGS.QPOSLAT;
        Uint32 count = (current > previous) ? current - previous : previous - current;

        // deal with over/underflow
        if( count > _ENCODER_MAX_COUNT/2 ) {
            count = _ENCODER_MAX_COUNT - count; // just subtract from max value
        }

        rpm = count * 60 * RPM_CALC_RATE_HZ / ENCODER_RESOLUTION;

        previous = current;
        ENCODER_REGS.QCLR.bit.UTO=1;       // Clear interrupt flag
    }

    return rpm;
}
