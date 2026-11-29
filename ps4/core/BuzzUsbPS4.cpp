// Reads a real wired Buzz! receiver (Namtai 054C:1000 or Logitech 054C:0002)
// through the PS4 libSceUsbd module and exposes its buttons and lamps to the
// emulated Buzz! device.
//
// Receiver protocol (verified on a Namtai 054C:1000):
//   input  : interrupt IN endpoint 0x81, 5-byte report
//            [0] [1] axes (unused), [2..4] 20 button bits, high nibble of [4] vendor
//   output : HID SET_REPORT (control, 0x21/0x09, wValue 0x0200), 7 bytes
//            [0] 0x00, [1..4] lamp of handset 1..4 (0xFF on, 0x00 off), [5..6] 0x00
//
// libSceUsbd behaves like libusb, but its synchronous transfers proved unusable
// on console: a 20 ms interrupt read returned only every 2-7 s, and a control
// transfer waited for a pending interrupt read on the same device. This bridge
// therefore uses the asynchronous API: one thread keeps an interrupt transfer
// always submitted, submits lamp control transfers when the lamps change, and
// runs the event loop with a 10 ms timeout.
//
// libSceUsbd has no stub library in the SDK, so its functions are resolved at
// run time from the system module.

#include "BuzzUsbPS4.h"
#include "ThreadAffinityPS4.h"

#include <orbis/Sysmodule.h>
#include <orbis/libkernel.h>
#include <orbis/_types/libusb.h>

#include <atomic>
#include <cstring>
#include <pthread.h>
#include <sys/time.h>
#include <unistd.h>

extern void ProbeLog(const char* format, ...);

namespace
{
	using FnInit = int32_t (*)();
	using FnOpenVidPid = libusb_device_handle* (*)(uint16_t, uint16_t);
	using FnClose = void (*)(libusb_device_handle*);
	using FnKernelDriverActive = int32_t (*)(libusb_device_handle*, int32_t);
	using FnDetachKernelDriver = int32_t (*)(libusb_device_handle*, int32_t);
	using FnClaimInterface = int32_t (*)(libusb_device_handle*, int32_t);
	using FnReleaseInterface = int32_t (*)(libusb_device_handle*, int32_t);
	using FnAllocTransfer = libusb_transfer* (*)(int32_t);
	using FnFreeTransfer = void (*)(libusb_transfer*);
	using FnSubmitTransfer = int32_t (*)(libusb_transfer*);
	using FnCancelTransfer = int32_t (*)(libusb_transfer*);
	using FnHandleEventsTimeout = int32_t (*)(struct timeval*);

	struct UsbdApi
	{
		FnInit init = nullptr;
		FnOpenVidPid open_vid_pid = nullptr;
		FnClose close = nullptr;
		FnKernelDriverActive kernel_driver_active = nullptr;
		FnDetachKernelDriver detach_kernel_driver = nullptr;
		FnClaimInterface claim_interface = nullptr;
		FnReleaseInterface release_interface = nullptr;
		FnAllocTransfer alloc_transfer = nullptr;
		FnFreeTransfer free_transfer = nullptr;
		FnSubmitTransfer submit_transfer = nullptr;
		FnCancelTransfer cancel_transfer = nullptr;
		FnHandleEventsTimeout handle_events_timeout = nullptr;
	};

	constexpr uint16_t kSonyVendor = 0x054C;
	constexpr uint16_t kProducts[] = {0x1000, 0x0002};
	constexpr unsigned char kInEndpoint = 0x81;
	constexpr unsigned char kControlEndpoint = 0x00;
	constexpr unsigned char kTransferTypeControl = 0;
	constexpr unsigned char kTransferTypeInterrupt = 3;
	constexpr int kLampReportSize = 7;
	constexpr int kControlSetupSize = 8;

	UsbdApi s_api;

	std::atomic<bool> s_started{false};
	// Set by Stop(); the event thread then releases the receiver and exits.
	std::atomic<bool> s_stop_requested{false};
	std::atomic<bool> s_thread_exited{false};
	std::atomic<bool> s_connected{false};
	std::atomic<uint32_t> s_buttons{0};
	// Buttons pressed since the emulated receiver last read them. A short tap
	// that starts and ends between two game polls would otherwise be lost.
	std::atomic<uint32_t> s_latched{0};

	// Bridge statistics for the periodic log line.
	std::atomic<uint32_t> s_stat_reports{0};
	std::atomic<uint32_t> s_stat_lamp_sends{0};
	std::atomic<uint32_t> s_stat_latched_taps{0};
	std::atomic<uint64_t> s_stat_max_lamp_us{0};
	// Report-to-game latency: time from a button change arriving at the bridge
	// to the emulated receiver handing that change to the game.
	std::atomic<uint64_t> s_change_us{0};
	std::atomic<uint64_t> s_stat_delivered{0};
	std::atomic<uint64_t> s_stat_delivery_sum_us{0};
	std::atomic<uint64_t> s_stat_delivery_max_us{0};

	// Lamp state requested by the game (written by the emulator thread).
	pthread_mutex_t s_lamp_mutex = PTHREAD_MUTEX_INITIALIZER;
	uint8_t s_lamp_report[kLampReportSize] = {};
	bool s_lamp_dirty = false;

	// Transfer state, owned by the event thread only (callbacks run inside
	// handle_events_timeout on that same thread).
	struct Session
	{
		libusb_device_handle* handle = nullptr;
		libusb_transfer* in_transfer = nullptr;
		libusb_transfer* lamp_transfer = nullptr;
		unsigned char in_buffer[8] = {};
		unsigned char lamp_buffer[kControlSetupSize + kLampReportSize] = {};
		uint8_t lamp_sent[kLampReportSize] = {};
		bool lamp_force = false;
		bool in_pending = false;
		bool lamp_pending = false;
		bool lost = false;
		uint32_t previous = 0;
		uint64_t lamp_submit_us = 0;
	};
	Session s_session;

	void UpdateMax(std::atomic<uint64_t>& target, uint64_t value)
	{
		uint64_t current = target.load(std::memory_order_relaxed);
		while (value > current && !target.compare_exchange_weak(current, value, std::memory_order_relaxed))
		{
		}
	}

	template <typename T>
	bool Resolve(int32_t module, const char* name, T& out)
	{
		void* address = nullptr;
		const int32_t result = sceKernelDlsym(module, name, &address);
		if (result != 0 || !address)
		{
			ProbeLog("Buzz USB: symbol %s not found (%#x)\n", name, result);
			return false;
		}
		out = reinterpret_cast<T>(address);
		return true;
	}

	bool LoadUsbd(UsbdApi& api)
	{
		const int sysmodule = sceSysmoduleLoadModule(ORBIS_SYSMODULE_USBD);
		ProbeLog("Buzz USB: load libSceUsbd sysmodule=%#x\n", sysmodule);

		static const char* const paths[] = {
			"libSceUsbd.sprx",
			"/system/common/lib/libSceUsbd.sprx",
			"/system/priv/lib/libSceUsbd.sprx",
		};
		int32_t module = -1;
		for (const char* path : paths)
		{
			module = static_cast<int32_t>(sceKernelLoadStartModule(path, 0, nullptr, 0, nullptr, nullptr));
			ProbeLog("Buzz USB: sceKernelLoadStartModule(%s)=%#x\n", path, module);
			if (module > 0)
				break;
		}
		if (module <= 0)
			return false;

		bool ok = Resolve(module, "sceUsbdInit", api.init);
		ok &= Resolve(module, "sceUsbdOpenDeviceWithVidPid", api.open_vid_pid);
		ok &= Resolve(module, "sceUsbdClose", api.close);
		ok &= Resolve(module, "sceUsbdClaimInterface", api.claim_interface);
		ok &= Resolve(module, "sceUsbdReleaseInterface", api.release_interface);
		ok &= Resolve(module, "sceUsbdAllocTransfer", api.alloc_transfer);
		ok &= Resolve(module, "sceUsbdFreeTransfer", api.free_transfer);
		ok &= Resolve(module, "sceUsbdSubmitTransfer", api.submit_transfer);
		ok &= Resolve(module, "sceUsbdCancelTransfer", api.cancel_transfer);
		ok &= Resolve(module, "sceUsbdHandleEventsTimeout", api.handle_events_timeout);
		// Optional: only used if the system has a driver bound to the receiver.
		Resolve(module, "sceUsbdKernelDriverActive", api.kernel_driver_active);
		Resolve(module, "sceUsbdDetachKernelDriver", api.detach_kernel_driver);
		return ok;
	}

	libusb_device_handle* OpenReceiver()
	{
		for (const uint16_t product : kProducts)
		{
			libusb_device_handle* handle = s_api.open_vid_pid(kSonyVendor, product);
			if (!handle)
				continue;

			if (s_api.kernel_driver_active && s_api.detach_kernel_driver && s_api.kernel_driver_active(handle, 0) == 1)
				ProbeLog("Buzz USB: detach kernel driver=%#x\n", s_api.detach_kernel_driver(handle, 0));

			const int32_t claim = s_api.claim_interface(handle, 0);
			if (claim != 0)
			{
				ProbeLog("Buzz USB: %04x:%04x found but claim interface failed (%#x)\n", kSonyVendor, product, claim);
				s_api.close(handle);
				continue;
			}
			ProbeLog("Buzz USB: receiver %04x:%04x opened\n", kSonyVendor, product);
			return handle;
		}
		return nullptr;
	}

	bool SubmitIn();

	void InCallback(libusb_transfer* transfer)
	{
		Session& s = s_session;
		s.in_pending = false;

		switch (transfer->status)
		{
			case LIBUSB_TRANSFER_COMPLETED:
				if (transfer->actual_length >= 5)
				{
					const unsigned char* r = transfer->buffer;
					const uint32_t buttons = static_cast<uint32_t>(r[2]) | (static_cast<uint32_t>(r[3]) << 8) |
					                         (static_cast<uint32_t>(r[4] & 0x0F) << 16);
					s_stat_reports.fetch_add(1, std::memory_order_relaxed);
					const uint32_t pressed = buttons & ~s.previous;
					if (pressed)
						s_latched.fetch_or(pressed, std::memory_order_acq_rel);
					if (buttons != s.previous)
					{
						const uint64_t now_us = sceKernelGetProcessTime();
						s_change_us.store(now_us, std::memory_order_release);
						// One line per button change, with the process time, so press/release
						// timing (and any batching by libSceUsbd) is visible in the log.
						ProbeLog("Buzz USB report: t_ms=%.1f buttons=%05x\n", static_cast<double>(now_us) / 1000.0, buttons);
					}
					s.previous = buttons;
					s_buttons.store(buttons, std::memory_order_release);
				}
				[[fallthrough]];
			case LIBUSB_TRANSFER_TIMED_OUT:
				if (!s.lost && !SubmitIn())
					s.lost = true;
				break;
			case LIBUSB_TRANSFER_CANCELLED:
				break;
			default:
				ProbeLog("Buzz USB: interrupt transfer status %d; receiver closed\n", static_cast<int>(transfer->status));
				s.lost = true;
				break;
		}
	}

	bool SubmitIn()
	{
		Session& s = s_session;
		libusb_transfer* t = s.in_transfer;
		t->dev_handle = s.handle;
		t->flags = 0;
		t->endpoint = kInEndpoint;
		t->type = kTransferTypeInterrupt;
		t->timeout = 0;
		t->length = sizeof(s.in_buffer);
		t->actual_length = 0;
		t->callback = InCallback;
		t->user_data = nullptr;
		t->buffer = s.in_buffer;
		const int32_t result = s_api.submit_transfer(t);
		if (result != 0)
		{
			ProbeLog("Buzz USB: submit interrupt transfer failed (%#x)\n", result);
			return false;
		}
		s.in_pending = true;
		return true;
	}

	void LampCallback(libusb_transfer* transfer)
	{
		Session& s = s_session;
		s.lamp_pending = false;
		UpdateMax(s_stat_max_lamp_us, sceKernelGetProcessTime() - s.lamp_submit_us);
		if (transfer->status != LIBUSB_TRANSFER_COMPLETED && transfer->status != LIBUSB_TRANSFER_CANCELLED)
			ProbeLog("Buzz USB: lamp transfer status %d\n", static_cast<int>(transfer->status));
	}

	// Submits the game's current lamp state if it changed and no lamp transfer
	// is in flight. Lamp traffic never blocks the button reads.
	void MaybeSubmitLamps()
	{
		Session& s = s_session;
		if (s.lamp_pending || !s.lamp_transfer)
			return;

		uint8_t report[kLampReportSize];
		pthread_mutex_lock(&s_lamp_mutex);
		const bool dirty = s_lamp_dirty;
		std::memcpy(report, s_lamp_report, sizeof(report));
		s_lamp_dirty = false;
		pthread_mutex_unlock(&s_lamp_mutex);
		if (!dirty && !s.lamp_force)
			return;
		if (!s.lamp_force && std::memcmp(report, s.lamp_sent, sizeof(report)) == 0)
			return;

		// Standard 8-byte control setup followed by the 7-byte report.
		unsigned char* b = s.lamp_buffer;
		b[0] = 0x21; // host to device, class, interface
		b[1] = 0x09; // SET_REPORT
		b[2] = 0x00; // wValue low: report id 0
		b[3] = 0x02; // wValue high: output report
		b[4] = 0x00; // wIndex: interface 0
		b[5] = 0x00;
		b[6] = kLampReportSize; // wLength
		b[7] = 0x00;
		std::memcpy(b + kControlSetupSize, report, kLampReportSize);

		libusb_transfer* t = s.lamp_transfer;
		t->dev_handle = s.handle;
		t->flags = 0;
		t->endpoint = kControlEndpoint;
		t->type = kTransferTypeControl;
		t->timeout = 200;
		t->length = kControlSetupSize + kLampReportSize;
		t->actual_length = 0;
		t->callback = LampCallback;
		t->user_data = nullptr;
		t->buffer = s.lamp_buffer;
		s.lamp_submit_us = sceKernelGetProcessTime();
		const int32_t result = s_api.submit_transfer(t);
		if (result != 0)
		{
			ProbeLog("Buzz USB: submit lamp transfer failed (%#x)\n", result);
			return;
		}
		s.lamp_pending = true;
		s.lamp_force = false;
		std::memcpy(s.lamp_sent, report, sizeof(report));
		s_stat_lamp_sends.fetch_add(1, std::memory_order_relaxed);
	}

	void PumpEvents(int timeout_us)
	{
		struct timeval tv;
		tv.tv_sec = 0;
		tv.tv_usec = timeout_us;
		s_api.handle_events_timeout(&tv);
	}

	void CloseSession()
	{
		Session& s = s_session;
		s_connected.store(false, std::memory_order_release);
		s_buttons.store(0, std::memory_order_release);
		s_latched.store(0, std::memory_order_release);

		if (s.in_pending)
			s_api.cancel_transfer(s.in_transfer);
		if (s.lamp_pending)
			s_api.cancel_transfer(s.lamp_transfer);
		// Let the cancelled transfers complete before freeing them.
		for (int i = 0; i < 100 && (s.in_pending || s.lamp_pending); ++i)
			PumpEvents(10000);
		if (s.in_pending || s.lamp_pending)
			ProbeLog("Buzz USB: transfers still pending after cancel; leaking them\n");
		else
		{
			if (s.in_transfer)
				s_api.free_transfer(s.in_transfer);
			if (s.lamp_transfer)
				s_api.free_transfer(s.lamp_transfer);
		}
		if (s.handle)
		{
			s_api.release_interface(s.handle, 0);
			s_api.close(s.handle);
		}
		s = Session{};
	}

	void* EventThread(void*)
	{
		// This thread is created from the EE thread and inherits its core (2),
		// where the EE runs at 100%: button reports then waited seconds for CPU
		// time and arrived in bursts. Move it to core 1 (idle during emulation)
		// and above normal priority; it sleeps almost all the time.
		PS4ThreadAffinity::PinCurrentThread("Buzz USB", 1);
		const int prio_result = scePthreadSetprio(scePthreadSelf(), 0x200);
		ProbeLog("Buzz USB: event thread priority 0x200 result=%#x\n", prio_result);

		if (!LoadUsbd(s_api))
		{
			ProbeLog("Buzz USB: libSceUsbd unavailable; real receiver disabled\n");
			return nullptr;
		}
		const int32_t init = s_api.init();
		ProbeLog("Buzz USB: sceUsbdInit=%#x\n", init);
		if (init < 0)
			return nullptr;

		bool reported_missing = false;
		while (!s_stop_requested.load(std::memory_order_acquire))
		{
			Session& s = s_session;
			if (!s.handle)
			{
				libusb_device_handle* handle = OpenReceiver();
				if (!handle)
				{
					if (!reported_missing)
					{
						ProbeLog("Buzz USB: no receiver found; retrying every 200 ms\n");
						reported_missing = true;
					}
					usleep(200000);
					continue;
				}
				reported_missing = false;
				s.handle = handle;
				s.in_transfer = s_api.alloc_transfer(0);
				s.lamp_transfer = s_api.alloc_transfer(0);
				if (!s.in_transfer || !s.lamp_transfer || !SubmitIn())
				{
					ProbeLog("Buzz USB: could not start transfers; retrying\n");
					CloseSession();
					sleep(1);
					continue;
				}
				// Push the game's last lamp state after a (re)connect.
				s.lamp_force = true;
				s_connected.store(true, std::memory_order_release);
			}

			MaybeSubmitLamps();
			PumpEvents(10000);

			if (s.lost)
			{
				CloseSession();
				usleep(200000);
			}
		}

		// Stop requested: cancel pending transfers and release the receiver so
		// the process can exit or relaunch without a transfer stuck in the system.
		if (s_session.handle)
		{
			static constexpr uint8_t lamps_off[kLampReportSize] = {};
			BuzzUsbPS4::SetLamps(lamps_off, kLampReportSize);
			MaybeSubmitLamps();
			for (int i = 0; i < 20 && s_session.lamp_pending; ++i)
				PumpEvents(10000);
			CloseSession();
		}
		ProbeLog("Buzz USB: bridge stopped\n");
		s_thread_exited.store(true, std::memory_order_release);
		return nullptr;
	}
} // namespace

void BuzzUsbPS4::Start()
{
	bool expected = false;
	if (!s_started.compare_exchange_strong(expected, true))
		return;

	pthread_t thread;
	const int result = pthread_create(&thread, nullptr, EventThread, nullptr);
	if (result != 0)
	{
		ProbeLog("Buzz USB: event thread not started (%d)\n", result);
		return;
	}
	pthread_detach(thread);
}

void BuzzUsbPS4::Stop()
{
	if (!s_started.load(std::memory_order_acquire) || s_thread_exited.load(std::memory_order_acquire))
		return;
	s_stop_requested.store(true, std::memory_order_release);
	// The event thread wakes at least every 10 ms (200 ms while searching).
	for (int i = 0; i < 200 && !s_thread_exited.load(std::memory_order_acquire); ++i)
		usleep(10000);
	if (!s_thread_exited.load(std::memory_order_acquire))
		ProbeLog("Buzz USB: bridge did not stop within 2 s\n");
}

bool BuzzUsbPS4::Connected()
{
	return s_connected.load(std::memory_order_acquire);
}

uint32_t BuzzUsbPS4::Buttons()
{
	// Current state plus any press not yet seen by the game; the latch is
	// consumed by this read, so the release shows on the following one.
	const uint32_t current = s_buttons.load(std::memory_order_acquire);
	const uint32_t latched = s_latched.exchange(0, std::memory_order_acq_rel);
	if (latched & ~current)
		s_stat_latched_taps.fetch_add(1, std::memory_order_relaxed);
	return current | latched;
}

void BuzzUsbPS4::NoteDelivered()
{
	const uint64_t change = s_change_us.exchange(0, std::memory_order_acq_rel);
	if (!change)
		return;
	const uint64_t latency = sceKernelGetProcessTime() - change;
	s_stat_delivered.fetch_add(1, std::memory_order_relaxed);
	s_stat_delivery_sum_us.fetch_add(latency, std::memory_order_relaxed);
	UpdateMax(s_stat_delivery_max_us, latency);
}

void BuzzUsbPS4::SetLamps(const uint8_t* report, int length)
{
	if (!report || length <= 0)
		return;

	pthread_mutex_lock(&s_lamp_mutex);
	std::memset(s_lamp_report, 0, sizeof(s_lamp_report));
	std::memcpy(s_lamp_report, report, length < kLampReportSize ? length : kLampReportSize);
	s_lamp_dirty = true;
	pthread_mutex_unlock(&s_lamp_mutex);
}

void BuzzUsbPS4::LogStats(double interval_s)
{
	if (!s_started.load(std::memory_order_acquire) || interval_s <= 0.0)
		return;
	const uint32_t reports = s_stat_reports.exchange(0, std::memory_order_relaxed);
	const uint32_t lamps = s_stat_lamp_sends.exchange(0, std::memory_order_relaxed);
	const uint32_t taps = s_stat_latched_taps.exchange(0, std::memory_order_relaxed);
	const uint64_t max_us = s_stat_max_lamp_us.exchange(0, std::memory_order_relaxed);
	const uint64_t delivered = s_stat_delivered.exchange(0, std::memory_order_relaxed);
	const uint64_t delivery_sum = s_stat_delivery_sum_us.exchange(0, std::memory_order_relaxed);
	const uint64_t delivery_max = s_stat_delivery_max_us.exchange(0, std::memory_order_relaxed);
	ProbeLog("Buzz USB stats: connected=%d reports_per_s=%.1f lamp_sends_per_s=%.1f latched_taps=%u max_lamp_ms=%.1f "
		"delivered=%llu to_game_avg_ms=%.1f to_game_max_ms=%.1f\n",
		s_connected.load(std::memory_order_relaxed) ? 1 : 0, reports / interval_s, lamps / interval_s, taps,
		static_cast<double>(max_us) / 1000.0, static_cast<unsigned long long>(delivered),
		delivered ? static_cast<double>(delivery_sum) / delivered / 1000.0 : 0.0, static_cast<double>(delivery_max) / 1000.0);
}
