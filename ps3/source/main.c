/* PS3PS solver. The server thread does the work; this one shows the status and talks to the system. */

#include <string.h>

#include <net/net.h>
#include <net/netctl.h>
#include <ppu-asm.h>
#include <sys/process.h>
#include <sys/systime.h>
#include <sys/thread.h>
#include <sysutil/sysutil.h>

#include "app.h"
#include "screen.h"
#include "server.h"
#include "spus.h"

SYS_PROCESS_PARAM(1001, 0x100000);

volatile int app_quitting;
volatile app_status_t app_status = { .state = "Starting" };

static void on_system_event(u64 status, u64 param, void *user)
{
	(void)param;
	(void)user;
	if (status == SYSUTIL_EXIT_GAME) app_quitting = 1;
}

static void show_status(float fps)
{
	union net_ctl_info info;

	memset(&info, 0, sizeof(info));
	if (netCtlGetInfo(NET_CTL_INFO_IP_ADDRESS, &info) == 0 && info.ip_address[0])
		screen_print(2, "Address:   %s:%d", info.ip_address, SERVER_PORT);
	else
		screen_print(2, "Address:   no network connection");
	screen_print(3, "Status:    %s", app_status.state);
	screen_print(4, "Client:    %s", app_status.client[0] ? (const char *)app_status.client : "-");
	screen_print(6, "Objects:   %u", app_status.particles);
	screen_print(7, "SPUs:      %u", app_status.workers);
	screen_print(8, "Compute:   %u.%03u ms per frame", app_status.compute_us / 1000, app_status.compute_us % 1000);
	screen_print(9, "Frames:    %.1f per second", fps);
}

int main(void)
{
	sys_ppu_thread_t server = 0;
	u64 last, exit_code;
	u32 last_frames = 0;
	s32 error;
	int serving = 0;

	if (!screen_start()) return 1;
	sysUtilRegisterCallback(SYSUTIL_EVENT_SLOT0, on_system_event, NULL);
	screen_print(0, "PS3PS solver: gravity, rigid bodies and liquids");
	screen_print(11, "Hold the PS button to quit.");

	if ((error = netInitialize()) < 0) {
		screen_print(3, "Could not start the network: %08x", error);
	} else if ((error = netCtlInit()) < 0) {
		screen_print(3, "Could not read the network state: %08x", error);
	} else if ((error = spus_start()) != 0) {
		screen_print(3, "Could not start the SPUs: %08x", error);
	} else if ((error = sysThreadCreate(&server, server_run, NULL, 1000, 0x10000, THREAD_JOINABLE, "server")) != 0) {
		screen_print(3, "Could not start the server: %08x", error);
	} else {
		serving = 1;
	}

	last = __gettime();
	while (!app_quitting) {
		const u64 now = __gettime();
		const float seconds = (float)(now - last) / sysGetTimebaseFrequency();
		if (serving && seconds >= 0.5f) {
			const u32 frames = app_status.frames;
			show_status((frames - last_frames) / seconds);
			last_frames = frames;
			last = now;
		}
		screen_flip(); /* paces the loop: one turn per display refresh */
		sysUtilCheckCallback();
	}

	if (serving) {
		sysThreadJoin(server, &exit_code);
		spus_stop();
	}
	netCtlTerm();
	netDeinitialize();
	sysUtilUnregisterCallback(SYSUTIL_EVENT_SLOT0);
	screen_stop();
	return 0;
}
