// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+
#include "Host.h"
#include "GS/GS.h"
#include "VMManager.h"
#include "MTGS.h"
#include "Config.h"
#include "BuildVersion.h"
#include "common/Console.h"
#include "common/FileSystem.h"
#include "common/WindowInfo.h"
#include "INISettingsInterface.h"
#include "PerformanceMetrics.h"
#include "common/Timer.h"
#include "ps4/core/IPUProfilePS4.h"
#include "ps4/core/EEEventProfilePS4.h"
#include "ps4/core/GSProfilePS4.h"
#include "ps4/core/WorkerProfilePS4.h"
#include "ps4/core/BuzzUsbPS4.h"
#include "SPU2/SPU2ThreadPS4.h"
#include <orbis/libkernel.h>
#include <string>
#include <mutex>
#include <cstring>
#include <deque>
#include <future>
#include <pthread.h>
#include <atomic>
// Defined in pcsx2/R5900.cpp and pcsx2/IopCounters.cpp (PS4 EE thread split).
extern std::atomic<u64> g_ps4_spu2_ticks, g_ps4_usb_ticks;
extern unsigned long long g_ps4_iop_exec_ticks, g_ps4_iop_event_ticks, g_ps4_iop_runs, g_ps4_iop_idle_skips;
extern u32 g_ps4_iop_pc_runs[131072];
extern u64 g_orbis_eret_skips;
extern u64 g_orbis_eret_block[4];
extern unsigned long long g_orbis_ee_waitvu_ticks, g_orbis_ee_vuring_ticks;
extern unsigned long long g_orbis_ee_waitgs_ticks, g_orbis_ee_stall_ticks, g_orbis_ee_vsyncq_ticks;
extern unsigned long long g_orbis_ee_throttle_ticks;
extern unsigned long long g_ps4_dmaint_calls[32], g_ps4_dmaint_sampled_ticks[32];
extern unsigned long long g_ps4_vif1_cmd_calls[128], g_ps4_vif1_cmd_sampled_ticks[128];
extern unsigned long long g_ps4_vif1_transfers, g_ps4_vif1_transfer_words;
extern u32 g_ps4_iop_pc_ticks[131072];
extern u32 iopMemRead32(u32 mem);
extern unsigned long long g_ps4_readback_lag_hits, g_ps4_readback_lag_misses, g_ps4_readback_lag_bypass;
// Defined in pcsx2/R5900OpcodeImpl.cpp (idle-yield fast-forward).
extern std::atomic<u64> g_ps4_yield_skips, g_ps4_yield_skipped_cycles;
extern std::atomic<u64> g_ps4_intc_spin_skips, g_ps4_intc_spin_skipped_cycles;

// (AI-assisted) CPU work is queued to the thread that owns VMManager and its memory.
static pthread_t s_cpu_thread;
static std::mutex s_queue_mutex;
static std::deque<std::function<void()>> s_cpu_queue;
static std::atomic<bool> s_cpu_queue_pending{false};
static u64 s_cpu_queue_drain_locks = 0; // CPU thread only.
u64 VMHostGetCPUQueueLockCount() { return s_cpu_queue_drain_locks; }
void VMHostSetCPUThread() { s_cpu_thread = pthread_self(); }
void VMHostDrainCPUQueue()
{
	// (AI-assisted) This runs at every EE event. Avoid locking an empty queue;
	// producers and the consumer update the hint while holding the same mutex.
	// Concurrent enqueue near the last pop still needs proper console testing.
	while (s_cpu_queue_pending.load(std::memory_order_acquire))
	{
		std::function<void()> task;
		{
			std::lock_guard lock(s_queue_mutex);
			++s_cpu_queue_drain_locks;
			if (s_cpu_queue.empty())
			{
				s_cpu_queue_pending.store(false, std::memory_order_release);
				break;
			}
			task = std::move(s_cpu_queue.front());
			s_cpu_queue.pop_front();
			s_cpu_queue_pending.store(!s_cpu_queue.empty(), std::memory_order_release);
		}
		task();
	}
}
void VMHostPoll();
extern void ProbeLog(const char*, ...);

namespace BuildVersion
{
	int GitTagHi = 0, GitTagMid = 0, GitTagLo = 1;
}

void Host::CommitBaseSettingChanges()
{
}

void Host::AddOSDMessage(std::string message, float)
{
	Console.WriteLn("OSD: %s", message.c_str());
}

void Host::AddIconOSDMessage(std::string key, const char*, std::string_view message, float)
{
	Console.WriteLn("OSD [%s]: %.*s", key.c_str(), static_cast<int>(message.size()), message.data());
}

void Host::AddKeyedOSDMessage(std::string key, std::string message, float)
{
	Console.WriteLn("OSD [%s]: %s", key.c_str(), message.c_str());
}

void Host::RemoveKeyedOSDMessage(std::string)
{
}

void Host::ClearOSDMessages()
{
}

void Host::ReportInfoAsync(std::string_view, std::string_view)
{
}

void Host::ReportErrorAsync(std::string_view title, std::string_view message)
{
	Console.Error("Host Error [%.*s]: %.*s", static_cast<int>(title.size()), title.data(),
		static_cast<int>(message.size()), message.data());
}

bool Host::RequestResetSettings(bool, bool, bool, bool, bool)
{
	return false;
}

void Host::RequestResizeHostDisplay(s32, s32)
{
}

void Host::RunOnCPUThread(std::function<void()> function, bool block)
{
	if (pthread_equal(pthread_self(), s_cpu_thread))
	{
		function();
		return;
	}
	auto task = std::make_shared<std::packaged_task<void()>>(std::move(function));
	auto done = task->get_future();
	{
		std::lock_guard lock(s_queue_mutex);
		s_cpu_queue.emplace_back([task]() { (*task)(); });
		s_cpu_queue_pending.store(true, std::memory_order_release);
	}
	if (block)
		done.wait();
}
void Host::RunOnGSThread(std::function<void()> function)
{
	MTGS::RunOnGSThread(std::move(function));
}

void Host::RefreshGameListAsync(bool)
{
}

void Host::CancelGameListRefresh()
{
}

void Host::RequestVMShutdown(bool, bool, bool)
{
	VMManager::SetState(VMState::Stopping);
}

void Host::OnVMStarting()
{
	Console.WriteLn("VM starting");
}

void Host::OnVMStarted()
{
	Console.WriteLn("VM started");
}

void Host::OnVMDestroyed()
{
	Console.WriteLn("VM destroyed");
}

void Host::OnVMPaused()
{
}

void Host::OnVMResumed()
{
}

void Host::OnGameChanged(const std::string& title, const std::string&, const std::string&, const std::string&, u32, u32)
{
	Console.WriteLn("Game changed: %s", title.c_str());
}

std::string Host::TranslatePluralToString(const char*, const char*, const char*, int)
{
	return "";
}

bool Host::InBatchMode()
{
	return false;
}

bool Host::InNoGUIMode()
{
	return true;
}

void Host::OpenURL(const std::string_view)
{
}

bool Host::CopyTextToClipboard(const std::string_view)
{
	return false;
}

std::string Host::GetTextFromClipboard()
{
	return "";
}

std::optional<WindowInfo> Host::AcquireRenderWindow(bool)
{
	WindowInfo info{};
	info.type = WindowInfo::Type::Surfaceless;
	info.surface_width = 1920;
	info.surface_height = 1080;
	info.surface_refresh_rate = 60.0f;
	return info;
}

void Host::ReleaseRenderWindow()
{
}

void Host::BeginPresentFrame()
{
}

bool Host::IsFullscreen()
{
	return false;
}

void Host::SetFullscreen(bool)
{
}

void Host::SetDefaultUISettings(SettingsInterface&)
{
}

std::unique_ptr<ProgressCallback> Host::CreateHostProgressCallback()
{
	return nullptr;
}

int Host::LocaleSensitiveCompare(std::string_view lhs, std::string_view rhs)
{
	if (lhs < rhs)
		return -1;
	if (lhs > rhs)
		return 1;
	return 0;
}

void Host::LoadSettings(SettingsInterface& si, std::unique_lock<std::mutex>&)
{
	// No persistent settings storage on PS4; use defaults.
}

void Host::OnPerformanceMetricsUpdated()
{
	// (AI-assisted) This callback runs on the GS thread, which owns these metrics.
	// Reading them from the CPU heartbeat would introduce unsynchronized access.
	static Common::Timer::Value first_update = Common::Timer::GetCurrentValue();
	static Common::Timer::Value last_log = 0;
	const auto now = Common::Timer::GetCurrentValue();
	if (last_log != 0 && Common::Timer::ConvertValueToSeconds(now - last_log) < 5.0)
		return;
	const double profile_interval = last_log ? Common::Timer::ConvertValueToSeconds(now - last_log) : 0.0;
	last_log = now;
	const auto fps_method = PerformanceMetrics::GetInternalFPSMethod();
	const char* method = fps_method == PerformanceMetrics::InternalFPSMethod::GSPrivilegedRegister ? "GS-reg" :
		fps_method == PerformanceMetrics::InternalFPSMethod::DISPFBBlit ? "FB-blit" : "unavailable";
	const double ee_usage = PerformanceMetrics::GetCPUThreadUsage();
	const double gs_usage = PerformanceMetrics::GetGSThreadUsage();
	const double vu_usage = PerformanceMetrics::GetVUThreadUsage();
	const float gpu_ms = PerformanceMetrics::GetGPUAverageTime();
	ProbeLog("Performance: seconds=%.1f PS2_Hz=%.2f Speed_pct=%.2f Game_FPS=%.2f FPS_method=%s "
		"Frame_ms=%.2f Frame_max_ms=%.2f EE_pct=%.2f EE_ms=%.2f GS_pct=%.2f GS_ms=%.2f "
		"VU1_pct=%.2f VU1_ms=%.2f CPU_timing=%s CPU_clock=owner_sampled_100ms GPU_pct=%.2f GPU_ms=%.2f GPU_timing=%s\n",
		Common::Timer::ConvertValueToSeconds(now - first_update), PerformanceMetrics::GetFPS(),
		PerformanceMetrics::GetSpeed(), PerformanceMetrics::GetInternalFPS(), method,
		PerformanceMetrics::GetAverageFrameTime(), PerformanceMetrics::GetMaximumFrameTime(),
		ee_usage, PerformanceMetrics::GetCPUThreadAverageTime(), gs_usage, PerformanceMetrics::GetGSThreadAverageTime(),
		vu_usage, PerformanceMetrics::GetVUThreadAverageTime(),
		(ee_usage + gs_usage + vu_usage > 0.0) ? "samples" : "no_samples",
		PerformanceMetrics::GetGPUUsage(), gpu_ms, gpu_ms > 0.0f ? "samples" : "no_samples");
	{
		const double per_s = profile_interval > 0.0 ? 1.0 / profile_interval : 0.0;
		auto ms = [per_s](std::atomic<u64>& ticks) {
			return Common::Timer::ConvertValueToMilliseconds(ticks.exchange(0, std::memory_order_relaxed)) * per_s;
		};
		static const double split_tsc_ms = 1000.0 / static_cast<double>(sceKernelGetTscFrequency());
		static unsigned long long ie_last, iv_last, ir_last, is_last;
		const double iop_exec = static_cast<double>(g_ps4_iop_exec_ticks - ie_last) * split_tsc_ms * per_s;
		const double iop_event = static_cast<double>(g_ps4_iop_event_ticks - iv_last) * split_tsc_ms * per_s;
		const double iop_runs = static_cast<double>(g_ps4_iop_runs - ir_last) * per_s;
		const double iop_skips = static_cast<double>(g_ps4_iop_idle_skips - is_last) * per_s;
		ie_last = g_ps4_iop_exec_ticks;
		iv_last = g_ps4_iop_event_ticks;
		ir_last = g_ps4_iop_runs;
		is_last = g_ps4_iop_idle_skips;
		const double spu2 = ms(g_ps4_spu2_ticks), usb = ms(g_ps4_usb_ticks);
		ProbeLog("EE thread split ms_per_s: IOP_exec=%.1f IOP_events=%.1f (of which SPU2=%.1f USB=%.1f) IOP_runs_per_s=%.0f IOP_idle_skips_per_s=%.0f\n",
			iop_exec, iop_event, spu2, usb, iop_runs, iop_skips);
		{
			// DMAC interrupt handlers and EE-side waits on the VU1/GS threads (TSC ticks).
			static const double tsc_ms = 1000.0 / static_cast<double>(sceKernelGetTscFrequency());
			static unsigned long long last[6];
			unsigned long long* const waits[6] = {&g_orbis_ee_waitvu_ticks, &g_orbis_ee_vuring_ticks,
				&g_orbis_ee_waitgs_ticks, &g_orbis_ee_stall_ticks, &g_orbis_ee_vsyncq_ticks, &g_orbis_ee_throttle_ticks};
			double w[6];
			for (int i = 0; i < 6; i++)
			{
				const unsigned long long now = *waits[i];
				w[i] = static_cast<double>(now - last[i]) * tsc_ms * per_s;
				last[i] = now;
			}
			ProbeLog("EE waits ms_per_s: wait_vu=%.1f vu_ring_full=%.1f wait_gs=%.1f gs_ring_stall=%.1f vsync_queue=%.1f throttle=%.1f\n",
				w[0], w[1], w[2], w[3], w[4], w[5]);
			// Interrupt handlers (R5900.h numbering), time estimated from 1-in-64 samples.
			static const int chans[] = {20, 1, 2, 10, 11, 0, 3, 4, 5, 6, 8, 9, 16, 17, 18, 19};
			static const char* const names[] = {"mtvu_busy", "vif1", "gif", "mfifo_vif", "mfifo_gif", "vif0", "ipu_from",
				"ipu_to", "sif0", "sif1", "spr_from", "spr_to", "gif_unit", "vu0_finish", "vu1_finish", "ipu_process"};
			static unsigned long long last_calls[32], last_ticks[32];
			char line[640];
			int len = snprintf(line, sizeof(line), "EE interrupt handlers ms_per_s(calls_per_s):");
			for (size_t i = 0; i < sizeof(chans) / sizeof(chans[0]); i++)
			{
				const int c = chans[i];
				const unsigned long long calls = g_ps4_dmaint_calls[c], ticks = g_ps4_dmaint_sampled_ticks[c];
				const double calls_s = static_cast<double>(calls - last_calls[c]) * per_s;
				const double ms_s = static_cast<double>(ticks - last_ticks[c]) * 64.0 * tsc_ms * per_s;
				last_calls[c] = calls;
				last_ticks[c] = ticks;
				if (calls_s >= 1.0 && len > 0 && len < static_cast<int>(sizeof(line)))
					len += snprintf(line + len, sizeof(line) - len, " %s=%.1f(%.0f)", names[i], ms_s, calls_s);
			}
			ProbeLog("%s\n", line);
			{
				// VIF1 commands handled through the table: top 6 by estimated time
				// (sampled 1 in 64), with calls per second; plus transfer sizes.
				static unsigned long long vc_last[128], vt_last[128], tr_last, tw_last;
				double est[128], calls[128];
				for (int c = 0; c < 128; c++)
				{
					est[c] = static_cast<double>(g_ps4_vif1_cmd_sampled_ticks[c] - vt_last[c]) * 64.0 * tsc_ms * per_s;
					calls[c] = static_cast<double>(g_ps4_vif1_cmd_calls[c] - vc_last[c]) * per_s;
					vt_last[c] = g_ps4_vif1_cmd_sampled_ticks[c];
					vc_last[c] = g_ps4_vif1_cmd_calls[c];
				}
				const double transfers = static_cast<double>(g_ps4_vif1_transfers - tr_last) * per_s;
				const double words = static_cast<double>(g_ps4_vif1_transfer_words - tw_last) * per_s;
				tr_last = g_ps4_vif1_transfers;
				tw_last = g_ps4_vif1_transfer_words;
				char vl[512];
				int vn = snprintf(vl, sizeof(vl), "VIF1 commands ms_per_s(calls_per_s): transfers_per_s=%.0f avg_words=%.1f |",
					transfers, transfers > 0 ? words / transfers : 0.0);
				for (int k = 0; k < 6; k++)
				{
					int best = -1;
					for (int c = 0; c < 128; c++)
						if (calls[c] > 0 && (best < 0 || est[c] > est[best]))
							best = c;
					if (best < 0 || vn <= 0 || vn >= static_cast<int>(sizeof(vl)))
						break;
					vn += snprintf(vl + vn, sizeof(vl) - vn, " %02x=%.1f(%.0f)", best, est[best], calls[best]);
					calls[best] = 0;
				}
				ProbeLog("%s\n", vl);
				static unsigned long long lh_last, lm_last, lb_last;
				const double lag_hits = static_cast<double>(g_ps4_readback_lag_hits - lh_last) * per_s;
				const double lag_misses = static_cast<double>(g_ps4_readback_lag_misses - lm_last) * per_s;
				const double lag_bypass = static_cast<double>(g_ps4_readback_lag_bypass - lb_last) * per_s;
				lh_last = g_ps4_readback_lag_hits;
				lm_last = g_ps4_readback_lag_misses;
				lb_last = g_ps4_readback_lag_bypass;
				if (lag_hits + lag_misses + lag_bypass > 0)
					ProbeLog("GS readback lag per_s: late=%.0f first=%.0f exact_partial=%.0f\n", lag_hits, lag_misses, lag_bypass);
				static u64 ra_count_last[16], ra_late_last[16];
				for (int i = 0; i < 16; i++)
				{
					const PS4ReadbackArea& a = g_ps4_readback_areas[i];
					const u64 count = a.count, late = a.late;
					const double count_s = static_cast<double>(count - ra_count_last[i]) * per_s;
					const double late_s = static_cast<double>(late - ra_late_last[i]) * per_s;
					ra_count_last[i] = count;
					ra_late_last[i] = late;
					if (count_s <= 0.0)
						continue;
					ProbeLog("GS readback area %d: sbp=%04x sbw=%u spsm=%02x x=%u y=%u w=%u h=%u qwc=%u per_s=%.1f late_per_s=%.1f total=%llu\n", i,
						static_cast<u32>(a.bitbltbuf & 0x3fff), static_cast<u32>((a.bitbltbuf >> 16) & 0x3f),
						static_cast<u32>((a.bitbltbuf >> 24) & 0x3f), static_cast<u32>(a.trxpos & 0x7ff),
						static_cast<u32>((a.trxpos >> 16) & 0x7ff), static_cast<u32>(a.trxreg & 0xfff),
						static_cast<u32>((a.trxreg >> 32) & 0xfff), a.qwc, count_s, late_s,
						static_cast<unsigned long long>(count));
				}
			}
			{
				// IOP hot spots: top 5 16-byte blocks (IOP RAM offset) by time, with the code around them.
				u32 top_t[5] = {}, top_b[5] = {};
				unsigned long long total = 0;
				static u32 pc_runs[131072];
				for (u32 b = 0; b < 131072; b++)
				{
					const u32 v = g_ps4_iop_pc_ticks[b];
					pc_runs[b] = g_ps4_iop_pc_runs[b];
					g_ps4_iop_pc_runs[b] = 0;
					if (!v)
						continue;
					g_ps4_iop_pc_ticks[b] = 0;
					total += v;
					for (int i = 0; i < 5; i++)
					{
						if (v > top_t[i])
						{
							for (int j = 4; j > i; j--)
							{
								top_t[j] = top_t[j - 1];
								top_b[j] = top_b[j - 1];
							}
							top_t[i] = v;
							top_b[i] = b;
							break;
						}
					}
				}
				for (int i = 0; i < 5 && top_t[i] && total; i++)
				{
					const u32 a = top_b[i] << 4;
					const u32 c = a >= 16 ? a - 16 : a;
					ProbeLog("IOP hot %d: pc=%08x ms_per_s=%.1f share=%.1f%% runs_per_s=%.0f code@%08x=%08x %08x %08x %08x %08x %08x %08x %08x\n", i, a,
						static_cast<double>(top_t[i]) * 16.0 * tsc_ms * per_s, 100.0 * top_t[i] / static_cast<double>(total),
						static_cast<double>(pc_runs[top_b[i]]) * per_s, c,
						iopMemRead32(c), iopMemRead32(c + 4), iopMemRead32(c + 8), iopMemRead32(c + 12),
						iopMemRead32(c + 16), iopMemRead32(c + 20), iopMemRead32(c + 24), iopMemRead32(c + 28));
				}
			}
		}
		ProbeLog("EE idle-yield fast-forward: skips_per_s=%.0f skipped_ee_cycles_per_s=%.0f\n",
			g_ps4_yield_skips.exchange(0, std::memory_order_relaxed) * per_s,
			g_ps4_yield_skipped_cycles.exchange(0, std::memory_order_relaxed) * per_s);
		{
			static u64 skips_last, block_last[4];
			double blk[4];
			for (int i = 0; i < 4; i++)
			{
				blk[i] = static_cast<double>(g_orbis_eret_block[i] - block_last[i]) * per_s;
				block_last[i] = g_orbis_eret_block[i];
			}
			const double skips = static_cast<double>(g_orbis_eret_skips - skips_last) * per_s;
			skips_last = g_orbis_eret_skips;
			if (skips + blk[0] + blk[1] + blk[2] + blk[3] > 0)
				ProbeLog("EE ERET event tests skipped_per_s=%.0f kept_by: intc=%.0f dmac=%.0f timer=%.0f vu0=%.0f\n",
					skips, blk[0], blk[1], blk[2], blk[3]);
		}
		ProbeLog("EE intc-spin fast-forward: skips_per_s=%.0f skipped_ee_cycles_per_s=%.0f\n",
			g_ps4_intc_spin_skips.exchange(0, std::memory_order_relaxed) * per_s,
			g_ps4_intc_spin_skipped_cycles.exchange(0, std::memory_order_relaxed) * per_s);
	}
	BuzzUsbPS4::LogStats(profile_interval);
	SPU2Thread::LogStats(profile_interval);
	PS4IPUProfile::LogInterval(profile_interval);
	PS4EEEventProfile::LogInterval(profile_interval);
	PS4GSProfile::LogInterval(profile_interval);
	PS4WorkerProfile::LogInterval(profile_interval);
	ProbeLog("Render configuration: internal_scale=%.2f aspect_mode=%u\n",
		static_cast<double>(GSConfig.UpscaleMultiplier), static_cast<unsigned>(GSConfig.AspectRatio));
}

void Host::CheckForSettingsChanges(const Pcsx2Config&)
{
}

void Host::PumpMessagesOnCPUThread()
{
	::VMHostPoll();
}

s32 Host::Internal::GetTranslatedStringImpl(const std::string_view, const std::string_view message, char* buffer, size_t capacity)
{
	if (capacity < message.size())
		return -1;
	std::memcpy(buffer, message.data(), message.size());
	return static_cast<s32>(message.size());
}
