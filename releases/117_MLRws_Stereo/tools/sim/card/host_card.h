/*
 * Host stand-in for ComputerCard.h, so main.cpp's MLRCard (the grid UI and
 * the record state machine) runs on a computer around the real engine.
 * Defines COMPUTERCARD_H first, so main.cpp's own #include of the card
 * header is skipped. The jacks, knobs and switch are plain fields the test
 * sets; SimStep() runs one ProcessSample() and keeps the outputs.
 */
#ifndef COMPUTERCARD_H
#define COMPUTERCARD_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "hardware/flash.h"
#include "pico/platform.h"
#include "pico/time.h"
#include "mlr.h"

#ifdef MLR_PERF_PROFILING
extern "C" volatile uint32_t mlr_perf_isr_steal, mlr_perf_defer_underruns, mlr_perf_defer_min_level;
extern "C" volatile uint32_t mlr_perf_worker_cyc_max, mlr_perf_worker_cyc_sum, mlr_perf_pwm_cyc_sum;
#endif
static bool     cc_lpf_on = false;
static uint32_t cc_lpf_hz = 0u;
static inline void cc_set_input_lpf(uint32_t hz) { cc_lpf_hz = hz; cc_lpf_on = hz != 0u; }

class ComputerCard
{
public:
	enum Knob {Main, X, Y};
	enum Switch {Down, Middle, Up};
	enum Input {Audio1, Audio2, CV1, CV2, Pulse1, Pulse2};
	enum HardwareVersion_t {Proto1=0x2a, Proto2_Rev1=0x30, Rev1_1=0x0C, Unknown=0xFF};
	enum USBPowerState_t {DFP, UFP, Unsupported};

	struct SimInputs {
		int32_t knobs[3] = { 2048, 4095, 2048 };
		Switch  sw = Middle;
		int16_t audio[2] = { 0, 0 };
		int16_t cv[2] = { 0, 0 };
		bool    pulse[2] = { false, false };
		bool    connected[6] = { false, false, false, false, false, false };
		bool    pulseOut[2] = { false, false };  /* last levels written */
	};
	SimInputs sim;
	int16_t sim_out[2] = { 0, 0 };
	USBPowerState_t sim_power = DFP;
	/* What the card sees while its constructor runs (the boot): set these
	 * before constructing it. */
	static SimInputs sim_boot;
	static USBPowerState_t sim_boot_power;

	ComputerCard() { thisptr = this; sim = sim_boot; sim_power = sim_boot_power; }
	virtual ~ComputerCard() {}
	void Run() {}
	static void StartCVPWMIRQ() {}
	void EnableNormalisationProbe() {}
	static ComputerCard *ThisPtr() { return thisptr; }

	/* One audio sample: the inputs as set, then ProcessSample(). */
	void SimStep()
	{
		last_switch_ = cur_switch_;
		cur_switch_ = sim.sw;
		last_pulse_[0] = cur_pulse_[0]; last_pulse_[1] = cur_pulse_[1];
		cur_pulse_[0] = sim.pulse[0]; cur_pulse_[1] = sim.pulse[1];
		ProcessSample();
	}

protected:
	virtual void ProcessSample() = 0;

	int32_t KnobVal(Knob i) { return sim.knobs[i]; }
	Switch SwitchVal() { return cur_switch_; }
	bool SwitchChanged() { return cur_switch_ != last_switch_; }
	void AudioOut(int i, int16_t v) { sim_out[i ? 1 : 0] = v; }
	void AudioOut1(int16_t v) { sim_out[0] = v; }
	void AudioOut2(int16_t v) { sim_out[1] = v; }
	void CVOut(int, int16_t) {}
	void CVOut1(int16_t) {}
	void CVOut2(int16_t) {}
	void CVOut1MIDINote(uint8_t) {}
	void CVOut2MIDINote(uint8_t) {}
	void PulseOut(int i, bool v) { sim.pulseOut[i ? 1 : 0] = v; }
	void PulseOut1(bool v) { sim.pulseOut[0] = v; }
	void PulseOut2(bool v) { sim.pulseOut[1] = v; }
	int16_t AudioIn(int i) { return sim.audio[i ? 1 : 0]; }
	int16_t AudioIn1() { return sim.audio[0]; }
	int16_t AudioIn2() { return sim.audio[1]; }
	int16_t CVIn(int i) { return sim.cv[i ? 1 : 0]; }
	int16_t CVIn1() { return sim.cv[0]; }
	int16_t CVIn2() { return sim.cv[1]; }
	bool PulseIn(int i) { return cur_pulse_[i ? 1 : 0]; }
	bool PulseIn1() { return cur_pulse_[0]; }
	bool PulseIn2() { return cur_pulse_[1]; }
	bool PulseIn1RisingEdge() { return cur_pulse_[0] && !last_pulse_[0]; }
	bool PulseIn1FallingEdge() { return !cur_pulse_[0] && last_pulse_[0]; }
	bool PulseIn2RisingEdge() { return cur_pulse_[1] && !last_pulse_[1]; }
	bool PulseIn2FallingEdge() { return !cur_pulse_[1] && last_pulse_[1]; }
	bool Connected(Input i) { return sim.connected[i]; }
	bool Disconnected(Input i) { return !sim.connected[i]; }
	void LedBrightness(uint32_t, uint16_t) {}
	void LedOn(uint32_t, bool = true) {}
	void LedOff(uint32_t) {}
	USBPowerState_t USBPowerState() { return sim_power; }
	HardwareVersion_t HardwareVersion() const { return Rev1_1; }
	uint64_t UniqueCardID() const { return 1; }
	bool CVOutsCalibrated() const { return true; }

private:
	static inline ComputerCard *thisptr = nullptr;
	Switch cur_switch_ = Middle, last_switch_ = Middle;
	bool cur_pulse_[2] = { false, false }, last_pulse_[2] = { false, false };
};
inline ComputerCard::SimInputs ComputerCard::sim_boot{};
inline ComputerCard::USBPowerState_t ComputerCard::sim_boot_power = ComputerCard::DFP;

#endif
