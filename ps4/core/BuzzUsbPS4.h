// Bridge between a real wired Buzz! receiver plugged into the PS4 and the
// emulated PCSX2 Buzz! device (pcsx2/USB/usb-pad/usb-buzz.cpp).
#pragma once

#include <cstdint>

namespace BuzzUsbPS4
{
	// Starts the reader thread once; later calls do nothing.
	void Start();

	// Releases the receiver and ends the thread (before process exit/relaunch).
	void Stop();

	// True while a supported receiver is open and its reports are being read.
	bool Connected();

	// The 20 button bits exactly as the receiver reports them:
	// bit = 5 * handset + {0 red, 1 yellow, 2 green, 3 orange, 4 blue}.
	uint32_t Buttons();

	// Called when the emulated receiver hands a changed report to the game.
	void NoteDelivered();

	// Queues the HID output report the game sent to the emulated receiver
	// (lamps). The reader thread forwards it to the real receiver.
	void SetLamps(const uint8_t* report, int length);

	// Logs bridge counters for the last interval and resets them.
	void LogStats(double interval_s);
} // namespace BuzzUsbPS4
