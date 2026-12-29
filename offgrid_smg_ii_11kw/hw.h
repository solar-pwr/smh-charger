//    Custom firmware for EASUN ISolar-SMH-II-7K solar inverter charger
//    Copyright (C) 2025-2026 Jakub Strnad
//
//    This program is free software: you can redistribute it and/or modify
//    it under the terms of the GNU General Public License as published by
//    the Free Software Foundation, either version 3 of the License, or
//    (at your option) any later version.
//
//    This program is distributed in the hope that it will be useful,
//    but WITHOUT ANY WARRANTY; without even the implied warranty of
//    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//    GNU General Public License for more details.
//
//    You should have received a copy of the GNU General Public License
//    along with this program.  If not, see <https://www.gnu.org/licenses/>.

#ifndef HW_H
#define HW_H

#define GLOBAL_Q 16

#include "DSP28x_Project.h"
#include "IQmathLib.h"

#include <stdint.h>

#define NOP __asm(" NOP")
#define DSP_CLK 90000000.0 // 90 Mhz

#define ADC_VINV AdcResult.ADCRESULT0
#define ADC_VGRID AdcResult.ADCRESULT1
#define ADC_IDCDC AdcResult.ADCRESULT2
#define ADC_VBAT AdcResult.ADCRESULT3
#define ADC_VINVDC AdcResult.ADCRESULT5
#define ADC_IINV AdcResult.ADCRESULT6
#define ADC_VBUS AdcResult.ADCRESULT7
#define ADC_ICTH AdcResult.ADCRESULT9

#define ADC_TBOOST AdcResult.ADCRESULT4
#define ADC_TMOSFET AdcResult.ADCRESULT4

#define ADC_TIGBT AdcResult.ADCRESULT8
#define ADC_ICTL AdcResult.ADCRESULT8

#define ADC_VPV1 AdcResult.ADCRESULT10
#define ADC_VPV2 AdcResult.ADCRESULT10

#define ADC_IPV AdcResult.ADCRESULT15

#define PERIOD 1800 // orig: 2344
#define FAN_PERIOD 4499
#define DCDC_PERIOD 865 // orig: 865
#define DCDC_DUTY 290 // orig: 357 (deadtime = 151)
#define DCDC_LOWDUTY 100

const _iq dcdcRatio = _IQ(7.0);
const _iq vInvFactor = _IQ((665.0 * 4 + 10.0) / 8.66 * 3.3 / 4096.0);
const _iq vGridFactor = _IQ((665.0 * 4 + 10.0) / 8.66 * 3.3 / 4096.0);
const _iq iDcdcFactor = _IQ(30.0 / 0.8 * 3.3 / 4096.0);
const _iq vBatFactor = _IQ((1000.0 * 4 + 15.0) / 100.0 * 3.3 / 4096.0);
const _iq iInvFactor = _IQ(1000.0 * 0.375 / 15.0 * 70.0 / 15.0 * 3.3 / 4096.0);
const _iq vBusFactor = _IQ((1000.0 * 3 + 15.0) / 15.0 * 3.3 / 4096.0);
const _iq vPvFactor = _IQ((1000.0 * 3 + 15.0) / 15.0 * 3.3 / 4096.0);
const _iq iPvFactor = _IQ(25.0 * 4.99 / 10.0 * 3.3 / 4096.0);
const _iq vInvDcFactor = _IQ(1.0 / 7.8 * 3.3 / 4096.0); // quite inaccurate in IQ16 but no problem
//const _iq ivComp = _IQ(0.00002 * 50.0 * PERIOD / 3); // output capacitor power factor compensation

const _iq iMaxDcdcShutdown = _IQ(0.5); // maximum current allowed when shutting down the DC/DC converter
const int16_t iInvRawLimit = 383; // 36A - PWM will turn off if this is exceeded
const _iq iDcdcLimit = _IQ(20.0); // 20A

void delay(uint32_t cycles) {
	uint32_t start = CpuTimer0Regs.TIM.all;
	while (start - CpuTimer0Regs.TIM.all < cycles);
}

inline void mux0() {
	GpioDataRegs.GPACLEAR.bit.GPIO12 = 1;
}

inline void mux1() {
	GpioDataRegs.GPASET.bit.GPIO12 = 1;
}

inline void smpsOn() {
	GpioDataRegs.GPBCLEAR.bit.GPIO44 = 1;
}

inline void smpsOff() {
	GpioDataRegs.GPBSET.bit.GPIO44 = 1;
}

inline void softStartOn() {
	GpioDataRegs.GPASET.bit.GPIO21 = 1;
}

inline void softStartOff() {
	GpioDataRegs.GPACLEAR.bit.GPIO21 = 1;
}

inline void dcdcOn() {
	EPwm7Regs.CMPA.half.CMPA = DCDC_PERIOD - DCDC_DUTY;
	EPwm7Regs.CMPB = DCDC_DUTY;
	EALLOW;
	EPwm7Regs.TZCLR.all = 0x0004;
	EDIS;
}

inline void dcdcLowDuty() {
	EPwm7Regs.CMPA.half.CMPA = DCDC_PERIOD - DCDC_LOWDUTY;
	EPwm7Regs.CMPB = DCDC_LOWDUTY;
	EALLOW;
	EPwm7Regs.TZCLR.all = 0x0004;
	EDIS;
}

inline void dcdcOff() {
	EALLOW;
	EPwm7Regs.TZFRC.all = 0x0004;
	EDIS;
	EPwm7Regs.CMPA.half.CMPA = DCDC_PERIOD;
	EPwm7Regs.CMPB = 0;
}

inline void gridRelayOn() {
	GpioDataRegs.GPASET.bit.GPIO16 = 1;
}

inline void gridRelayOff() {
	GpioDataRegs.GPACLEAR.bit.GPIO16 = 1;
}

inline uint16_t gridRelayGpioSts() {
	return GpioDataRegs.GPADAT.bit.GPIO16;
}

inline void outRelayOn() {
	GpioDataRegs.GPASET.bit.GPIO17 = 1;
}

inline void outRelayOff() {
	GpioDataRegs.GPACLEAR.bit.GPIO17 = 1;
}

inline uint16_t outRelayGpioSts() {
	return GpioDataRegs.GPADAT.bit.GPIO17;
}

inline void setFanPwm(uint16_t percent) {
	EPwm4Regs.CMPB = percent * (FAN_PERIOD / 100);
}

inline uint16_t keyEsc() { return GpioDataRegs.GPBDAT.bit.GPIO57; }
inline uint16_t keyUp() { return GpioDataRegs.GPBDAT.bit.GPIO58; }
inline uint16_t keyDown() { return GpioDataRegs.GPADAT.bit.GPIO18; }
inline uint16_t keyEnter() { return GpioDataRegs.GPBDAT.bit.GPIO52; }

inline void ioExpSclUp() { GpioDataRegs.GPBSET.bit.GPIO50 = 1; }
inline void ioExpSclDown() { GpioDataRegs.GPBCLEAR.bit.GPIO50 = 1; }
void ioExpSdaUp() { GpioDataRegs.GPASET.bit.GPIO19 = 1; EALLOW; GpioCtrlRegs.GPADIR.bit.GPIO19 = 1; EDIS; }
void ioExpSdaDown() { GpioDataRegs.GPACLEAR.bit.GPIO19 = 1; EALLOW; GpioCtrlRegs.GPADIR.bit.GPIO19 = 1; EDIS; }
inline void ioExpSdaFloat() { EALLOW; GpioCtrlRegs.GPADIR.bit.GPIO19 = 0; EDIS; }
inline uint16_t ioExpSdaRead() { return GpioDataRegs.GPADAT.bit.GPIO19; }

void gpioSetup() {
	EALLOW;

	GpioCtrlRegs.GPADIR.bit.GPIO10 = 1; // display data
	GpioCtrlRegs.GPADIR.bit.GPIO12 = 1; // multiplexer
	GpioCtrlRegs.GPADIR.bit.GPIO14 = 1; // display clock
	GpioDataRegs.GPASET.bit.GPIO15 = 1; // display chip select
	GpioCtrlRegs.GPADIR.bit.GPIO15 = 1; // display chip select
	GpioCtrlRegs.GPADIR.bit.GPIO16 = 1; // grid L relay
	GpioCtrlRegs.GPADIR.bit.GPIO17 = 1; // out L relay
	GpioCtrlRegs.GPADIR.bit.GPIO21 = 1; // softstart
	GpioCtrlRegs.GPBDIR.bit.GPIO44 = 1; // SMPS on

	GpioCtrlRegs.GPAPUD.bit.GPIO19 = 0; // SDA pullup enable
	GpioCtrlRegs.GPBDIR.bit.GPIO50 = 1; // SCL
}

void comSetBaud(uint32_t baud) {
	uint32_t tmp;
	uint16_t swreset;

	swreset = SciaRegs.SCICTL1.bit.SWRESET;
	SciaRegs.SCICTL1.bit.SWRESET = 0;
	tmp = DSP_CLK / 4 / 8;
	tmp = tmp / baud - 1;
	SciaRegs.SCIHBAUD = (tmp >> 8) & 0xff;
	SciaRegs.SCILBAUD = tmp & 0xff;
	SciaRegs.SCICTL1.bit.SWRESET = swreset;
}

void comSetup() {
	EALLOW;
	SciaRegs.SCIFFTX.all = 0x8000;
	SciaRegs.SCICCR.all = 0x0007; // 1 stop bit, No parity, 8-bit character, No loopback
	SciaRegs.SCICTL1.all = 0x0003;
	comSetBaud(9600);
	SciaRegs.SCICTL2.all = 0x0000; // Disable RxErr, Sleep, TX Wake, Diable Rx Interrupt, Tx Interrupt
	SciaRegs.SCICTL1.all = 0x0023; // Relinquish SCI-A from reset
	
	// Enable pull-ups on SCI-A pins
	GpioCtrlRegs.GPAPUD.bit.GPIO28 = 0;
	GpioCtrlRegs.GPAPUD.bit.GPIO29 = 0;
	
	// Enable the SCI-A pins
	GpioCtrlRegs.GPAMUX2.bit.GPIO28 = 1;
	GpioCtrlRegs.GPAMUX2.bit.GPIO29 = 1;
	
	// Input qual for SCI-A RX is asynch
	GpioCtrlRegs.GPAQSEL2.bit.GPIO28 = 3;
	GpioCtrlRegs.GPAQSEL2.bit.GPIO29 = 3;
	
	EDIS;
}

void epwmSetup() {
	EALLOW;
	SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;

	// TBCTL:
	// bit 15-14: 01 => emu stop at 0; this means, at zero,
	//                  all transistor driving PWMs should be OFF !
	//                  (at least in PFC charger mode)
	//            10 => free run
	// bit 13: PHSDIR direction after SYNC; set 1 for up-down, 0 for down count
	// bit 12-10: CLKDIV = /1
	// bit 9-7: HSPCLKDIV = /1 (default, not used)
	// bit 6: SWFSYNC = 0
	// bit 5-4: SYNCOSEL; 01 = EPWMxSYNCO at zero, 11 = disable EPWMxSYNCO
	// bit 3: PRDLD = 0; use shadow register
	// bit 2: PHSEN; 1 = use EPWMxSYNCI, load from TBCTR from TBPHS
	// bit 0-1: CTRMODE; 00 = up, 01 = down, 10 = up-down

	// inv N
	EPwm1Regs.TBCTL.all = 0x6012; // L: up-down count, EPWM1SYNCO
	EPwm1Regs.TBCTR = 0;
	//EPwm1Regs.TBPHS.all = 0;
	EPwm1Regs.TBPRD = PERIOD;
	EPwm1Regs.ETSEL.all = 0x0b00; // zero or period => ADCSOCA
	EPwm1Regs.ETPS.all = 0x0100; // pulse on each event
	EPwm1Regs.AQCTLA.all = 0x0061;
	EPwm1Regs.AQCTLB.all = 0x0601;
	EPwm1Regs.CMPA.half.CMPA = PERIOD;
	EPwm1Regs.CMPB = PERIOD;
	EPwm1Regs.AQSFRC.all = 0x002d; // clear output A & B

	// inv L
	EPwm2Regs.TBCTL.all = 0x6036; // N: up-down count, PHSEN (from EPWM1SYNCO)
	EPwm2Regs.TBCTR = 0;
	EPwm2Regs.TBPHS.all = 0;
	EPwm2Regs.TBPRD = PERIOD;
	EPwm2Regs.AQCTLA.all = 0x0061;
	EPwm2Regs.AQCTLB.all = 0x0601;
	EPwm2Regs.CMPA.half.CMPA = PERIOD;
	EPwm2Regs.CMPB = PERIOD;
	EPwm2Regs.AQSFRC.all = 0x002d; // clear output A & B

	// charging buck
	EPwm3Regs.TBCTL.all = 0x4031; // buck - down count
	EPwm3Regs.TBCTR = PERIOD;
	EPwm3Regs.TBPHS.all = 0;
	EPwm3Regs.TBPRD = PERIOD;
	EPwm3Regs.AQCTLA.all = 0x0049; // zero -> clear, period -> set, CMPA(decr.) -> clear
	EPwm3Regs.CMPA.half.CMPA = PERIOD;
	EPwm3Regs.AQSFRC.all = 0x002d; // clear output A & B

	// EPWM4B = fan
	EPwm4Regs.TBCTL.all = 0x8031; // down count
	EPwm4Regs.TBCTR = 0;
	EPwm4Regs.TBPRD = FAN_PERIOD;
	EPwm4Regs.AQCTLB.all = 0x0409;
	EPwm4Regs.CMPB = 0;
	EPwm4Regs.AQSFRC.all = 0x002d; // clear output A & B

	// EPWM5A/B = MPPT boost
	EPwm5Regs.TBCTL.all = 0x6032; // up-down count
	EPwm5Regs.TBCTR = 0;
	EPwm5Regs.TBPHS.all = 0;
	EPwm5Regs.TBPRD = PERIOD;
	EPwm5Regs.AQCTLA.all = 0x0061;
	EPwm5Regs.CMPA.half.CMPA = PERIOD;
	EPwm5Regs.AQSFRC.all = 0x002d; // clear output A & B

	// EPWM6A = beep

	// EPWM7A/B = DC/DC
	EPwm7Regs.TBCTL.all = 0xa032; // up-down count
	EPwm7Regs.TBCTR = 0;
	EPwm7Regs.TBPHS.all = 0;
	EPwm7Regs.TBPRD = DCDC_PERIOD;
	EPwm7Regs.AQCTLA.all = 0x0561;
	EPwm7Regs.AQCTLB.all = 0x0954;
	EPwm7Regs.CMPA.half.CMPA = DCDC_PERIOD;
	EPwm7Regs.CMPB = 0;
	EPwm7Regs.TZCTL.all = 0x000a; // trip zone -> A & B low
	EPwm7Regs.TZFRC.all = 0x0004; // one shot trip
	EPwm7Regs.AQSFRC.all = 0x002d; // clear output A & B

	EPwm1Regs.CMPCTL.all = 0x0000; // shadow reload on zero
	EPwm2Regs.CMPCTL.all = 0x0000; // shadow reload on zero
	EPwm3Regs.CMPCTL.all = 0x0000; // shadow reload on zero
	EPwm4Regs.CMPCTL.all = 0x0000; // shadow reload on zero
	EPwm5Regs.CMPCTL.all = 0x0000; // shadow reload on zero
	EPwm6Regs.CMPCTL.all = 0x0000; // shadow reload on zero
	EPwm7Regs.CMPCTL.all = 0x0000; // shadow reload on zero

	SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;

	GpioCtrlRegs.GPAMUX1.bit.GPIO0 = 1; // EPWM1A
	GpioCtrlRegs.GPAMUX1.bit.GPIO1 = 1; // EPWM1B
	GpioCtrlRegs.GPAMUX1.bit.GPIO2 = 1; // EPWM2A
	GpioCtrlRegs.GPAMUX1.bit.GPIO3 = 1; // EPWM2B
	GpioCtrlRegs.GPAMUX1.bit.GPIO4 = 1; // EPWM3A - buck
	GpioCtrlRegs.GPAMUX1.bit.GPIO7 = 1; // EPWM4B - fan
	GpioCtrlRegs.GPAMUX1.bit.GPIO8 = 1; // EPWM5A - MPPT boost
	GpioCtrlRegs.GPAMUX1.bit.GPIO9 = 1; // EPWM5B - MPPT boost
	GpioCtrlRegs.GPBMUX1.bit.GPIO40 = 1; // EPWM7A - DCDC
	GpioCtrlRegs.GPBMUX1.bit.GPIO41 = 1; // EPWM7B - DCDC
	EDIS;
}

inline void comTx(uint16_t data) {
	while (!SciaRegs.SCICTL2.bit.TXRDY);
	SciaRegs.SCITXBUF = data;
}

inline uint16_t comTxRdy() {
	return SciaRegs.SCICTL2.bit.TXRDY;
}

inline uint16_t comRx() {
	while (!SciaRegs.SCIRXST.bit.RXRDY);
	return SciaRegs.SCIRXBUF.bit.RXDT;
}

inline uint16_t comRxRdy() {
	return SciaRegs.SCIRXST.bit.RXRDY;
}

void adcSetup() {
	const uint16_t adcsocctl = 0x280a;
	
	EALLOW;
	
	AdcRegs.ADCCTL1.all = 0x0000;
	asm (" NOP");
	asm (" NOP");
	AdcRegs.ADCCTL1.all = 0x40e4; // power on, INPUTPULSEPOS = 1
	AdcRegs.ADCCTL2.all = 0x0002; // ADCCLK = SYSCLK, ADCNONOVERLAP = 1;
//	AdcRegs.SOCPRICTL.all = 0x0010; // reset
//	AdcRegs.SOCPRICTL.all = 0x0400; // reset, RRPOINTER = 0x20
	AdcRegs.ADCINTSOCSEL1.all = 0x0000;
	AdcRegs.ADCINTSOCSEL2.all = 0x0000;

	// sample 11 cycles, trigger by EPWM1->ADCSOCA
	AdcRegs.ADCSOC0CTL.all = adcsocctl | (0 << 6);
	AdcRegs.ADCSOC1CTL.all = adcsocctl | (1 << 6);
	AdcRegs.ADCSOC2CTL.all = adcsocctl | (2 << 6);
	AdcRegs.ADCSOC3CTL.all = adcsocctl | (3 << 6);
	AdcRegs.ADCSOC4CTL.all = adcsocctl | (4 << 6);
	AdcRegs.ADCSOC5CTL.all = adcsocctl | (5 << 6);
	AdcRegs.ADCSOC6CTL.all = adcsocctl | (6 << 6);
	AdcRegs.ADCSOC7CTL.all = adcsocctl | (7 << 6);
	AdcRegs.ADCSOC8CTL.all = adcsocctl | (8 << 6);
	AdcRegs.ADCSOC9CTL.all = adcsocctl | (9 << 6);
	AdcRegs.ADCSOC10CTL.all = adcsocctl | (10 << 6);
	AdcRegs.ADCSOC11CTL.all = adcsocctl | (11 << 6);
	AdcRegs.ADCSOC12CTL.all = adcsocctl | (12 << 6);
	AdcRegs.ADCSOC13CTL.all = adcsocctl | (13 << 6);
	AdcRegs.ADCSOC14CTL.all = adcsocctl | (14 << 6);
	AdcRegs.ADCSOC15CTL.all = adcsocctl | (15 << 6);

	AdcRegs.INTSEL1N2.all = 0x006f; // INT1 on EOC15, continuous

	AdcRegs.ADCINTFLGCLR.all |= 0x01ff;
	EDIS;
}

inline void buckSetPwm(int16_t pwm) {
	EPwm3Regs.CMPA.half.CMPA = PERIOD - pwm;
}

inline void buckPwmOff() {
	EPwm3Regs.AQSFRC.all = 0x0005; // clear output A
	EPwm3Regs.CMPA.half.CMPA = PERIOD;
	EPwm3Regs.AQSFRC.all = 0x0005; // clear output A
}

inline void pfcSetPwm(int16_t invPwm) {
	if (invPwm >= 0) {
		// To switch N or not to switch N ? Not sure if there's
		// any difference. Current goes through the diode anyways.
		EPwm1Regs.CMPB = PERIOD;
		EPwm2Regs.CMPB = PERIOD;

		EPwm1Regs.CMPA.half.CMPA = PERIOD - invPwm;
		EPwm2Regs.CMPA.half.CMPA = PERIOD - invPwm;
	} else {
		EPwm1Regs.CMPA.half.CMPA = PERIOD;
		EPwm2Regs.CMPA.half.CMPA = PERIOD;

		EPwm1Regs.CMPB = PERIOD + invPwm;
		EPwm2Regs.CMPB = PERIOD + invPwm;
	}
}

inline void pfcPwmOff() {
	EPwm1Regs.AQSFRC.all = 0x002d; // clear output A & B
	EPwm2Regs.AQSFRC.all = 0x002d; // clear output A & B

	EPwm1Regs.CMPA.half.CMPA = PERIOD;
	EPwm1Regs.CMPB = PERIOD;
	EPwm2Regs.CMPA.half.CMPA = PERIOD;
	EPwm2Regs.CMPB = PERIOD;
	
	EPwm1Regs.AQSFRC.all = 0x002d; // clear output A & B
	EPwm2Regs.AQSFRC.all = 0x002d; // clear output A & B
}

void lcdCsOn() {
	GpioDataRegs.GPASET.bit.GPIO14 = 1; // set CLK
	GpioDataRegs.GPACLEAR.bit.GPIO15 = 1; // clear CS
}

void lcdCsOff() {
	GpioDataRegs.GPASET.bit.GPIO15 = 1; // set CS
	GpioDataRegs.GPASET.bit.GPIO14 = 1; // set CLK
}

void lcdClkUp() {
	GpioDataRegs.GPASET.bit.GPIO14 = 1;
}

void lcdClkDown() {
	GpioDataRegs.GPACLEAR.bit.GPIO14 = 1;
}

void lcdDataUp() {
	GpioDataRegs.GPASET.bit.GPIO10 = 1;
}

void lcdDataDown() {
	GpioDataRegs.GPACLEAR.bit.GPIO10 = 1;
}

#endif
