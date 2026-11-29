// SPU2 mixing on its own thread (PS4).
//
// The SPU2 mixer (48 voices, reverb, output at 48 kHz) normally runs inline on
// the EE thread from TimeUpdate(). On the PS4 Jaguar it took 150-200 ms of every
// second of that thread. With this enabled, the EE thread only tells the mixer
// thread how far it may mix (Advance) and keeps going; every SPU2 register access
// or DMA first waits for the mixer to reach the current IOP cycle (SyncTo), so the
// IOP always sees exact SPU2 state. Interrupts raised while mixing are recorded
// and delivered by the EE thread at its next SPU2 call (at most kMaxLagCycles late).
//
// Disable with /data/PS4SX2/vm-no-spu2-thread.
#pragma once

#include "common/Pcsx2Types.h"

#if defined(PCSX2_PS4_VM_BOOT)
#define PCSX2_PS4_SPU2_THREAD 1

namespace SPU2Thread
{
	enum class Deferred : u32
	{
		Irq = 1,
		Dma4 = 2,
		Dma7 = 4,
	};

	// Starts the mixer thread unless disabled by marker. Call after SPU2 reset.
	void Start(u64 start_cycle);
	// Stops and joins the mixer thread (SPU2::Close and before resets/freezes).
	void Stop();
	bool Enabled();

	// EE thread: allow mixing up to cycle, without waiting (bounded lag).
	void Advance(u64 cycle);
	// EE thread: mix up to cycle and wait until done; SPU2 state is then exact.
	void SyncTo(u64 cycle);
	// EE thread: wait until everything already allowed has been mixed.
	void Drain();
	// EE thread: deliver interrupts recorded by the mixer thread.
	void FlushDeferred();

	// Called by the IOP interrupt entry points: on the mixer thread the interrupt
	// is recorded for FlushDeferred and true is returned; elsewhere false.
	bool DeferIfMixer(Deferred what);

	// Statistics for the periodic log line.
	// SPU2read: counts register reads for the statistics line.
	void NoteRead(u32 rmem, u16 value);
	void CountWrite();
	void LogStats(double interval_s);
} // namespace SPU2Thread

#endif
