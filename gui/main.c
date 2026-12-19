#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include "physics.h"
#include "render.h"
#include "synthetic_assets.h"
#include "track.h"
#include "vehicle.h"
#include "world.h"

enum {
	TICK_MS = 10,
	SIM_TICKS_PER_SECOND = 100,
	MAX_CATCHUP_TICKS = 25,
	WINDOW_WIDTH = 960,
	WINDOW_HEIGHT = 600,
};

static int state_is_finite(const CHmsStateDyna *state)
{
	const float *values = (const float *)state;
	for (size_t i = 0; i < sizeof(*state) / sizeof(float); ++i) {
		if (!isfinite(values[i]))
			return 0;
	}
	return 1;
}

static void set_inputs(
	TMNFRaceInputs *input, int accelerate, int brake,
	int steer_left, int steer_right)
{
	memset(input, 0, sizeof(*input));
	input->accelerate = accelerate;
	input->brake = brake;
	input->steer_left = steer_left;
	input->steer_right = steer_right;
}

static void step_simulation(TmnfWorld *world, const TMNFRaceInputs *input)
{
	CTrackManiaControlPlayerInput_UpdateVehicleStateFromInputs(
		input, World_GetPlayerVehicle(world));
	World_AdvanceTimer(world, TICK_MS);
	CHmsZoneDynamic_PhysicsStep2(World_GetPhysicsWorld(world), TICK_MS);
}

static float local_forward_speed(const CHmsStateDyna *state)
{
	return state->linVel.x * state->rot.m[2] +
		state->linVel.y * state->rot.m[5] +
		state->linVel.z * state->rot.m[8];
}

static float heading_yaw(const CHmsStateDyna *state)
{
	return atan2f(state->rot.m[2], state->rot.m[8]);
}

static float horizontal_distance(const GmVec3 *a, const GmVec3 *b)
{
	float dx = a->x - b->x;
	float dz = a->z - b->z;
	return sqrtf(dx * dx + dz * dz);
}

static int run_self_test(void)
{
	SyntheticAssets assets;
	char error[256] = { 0 };
	if (!SyntheticAssets_Ensure(&assets, error, sizeof(error))) {
		fprintf(stderr, "self-test: %s\n", error);
		return 1;
	}
	printf("assets: %s\n", assets.directory);

	TmnfTrack *track = TmnfTrack_Load(
		assets.track_path, assets.track_sha256);
	printf("track: entries=%u surfaces=%u meshes=%u faces=%u\n",
		track->entry_count, track->surface_count, track->mesh_count,
		track->meshes[0].face_count);

	TmnfWorld *world = World_Create(track, assets.vehicle_path);
	GmIso4 spawn;
	SyntheticAssets_GetSpawnIso(&spawn);
	World_Respawn(world, &spawn);

	const CHmsStateDyna *state = World_GetPlayerState(world);
	GmVec3 start_pos = state->pos;
	float start_yaw = heading_yaw(state);
	int finite_ok = 1;
	int bounds_ok = 1;
	int tick = 0;

	/* Let the suspension settle with no inputs. */
	TMNFRaceInputs idle;
	set_inputs(&idle, 0, 0, 0, 0);
	for (int i = 0; i < 100; ++i) {
		step_simulation(world, &idle);
		if (!state_is_finite(state))
			finite_ok = 0;
		tick++;
	}
	printf("settled: pos=(%.3f %.3f %.3f) vel=(%.3f %.3f %.3f)\n",
		state->pos.x, state->pos.y, state->pos.z,
		state->linVel.x, state->linVel.y, state->linVel.z);

	/* Throttle straight ahead. */
	TMNFRaceInputs accel;
	set_inputs(&accel, 1, 0, 0, 0);
	for (int i = 0; i < 300; ++i) {
		step_simulation(world, &accel);
		if (!state_is_finite(state))
			finite_ok = 0;
		if (fabsf(state->pos.x) > 82.0f || fabsf(state->pos.z) > 82.0f ||
			state->pos.y < -5.0f || state->pos.y > 80.0f)
			bounds_ok = 0;
		tick++;
	}
	float forward_distance = state->pos.z - start_pos.z;
	float forward_speed = local_forward_speed(state);
	printf("throttle: pos=(%.3f %.3f %.3f) forward=%.3f speed_z=%.3f gear=%d\n",
		state->pos.x, state->pos.y, state->pos.z,
		forward_distance, forward_speed,
		World_GetPlayerVehicle(world)->engine.gear);

	/* Steer while driving and check heading/lateral change. */
	TMNFRaceInputs steer;
	set_inputs(&steer, 1, 0, 0, 1);
	GmVec3 steer_start = state->pos;
	for (int i = 0; i < 120; ++i) {
		step_simulation(world, &steer);
		if (!state_is_finite(state))
			finite_ok = 0;
		if (fabsf(state->pos.x) > 82.0f || fabsf(state->pos.z) > 82.0f ||
			state->pos.y < -5.0f || state->pos.y > 80.0f)
			bounds_ok = 0;
		tick++;
	}
	float yaw_change = heading_yaw(state) - start_yaw;
	while (yaw_change > 3.14159265f) yaw_change -= 6.2831853f;
	while (yaw_change < -3.14159265f) yaw_change += 6.2831853f;
	float lateral_change = fabsf(state->pos.x - steer_start.x);
	printf("steer: yaw=%.3f lateral=%.3f pos=(%.3f %.3f %.3f)\n",
		yaw_change, lateral_change,
		state->pos.x, state->pos.y, state->pos.z);

	/* Brake from speed. */
	float speed_before_brake = local_forward_speed(state);
	TMNFRaceInputs brake;
	set_inputs(&brake, 0, 1, 0, 0);
	for (int i = 0; i < 80; ++i) {
		step_simulation(world, &brake);
		if (!state_is_finite(state))
			finite_ok = 0;
		if (fabsf(state->pos.x) > 82.0f || fabsf(state->pos.z) > 82.0f ||
			state->pos.y < -5.0f || state->pos.y > 80.0f)
			bounds_ok = 0;
		tick++;
	}
	float speed_after_brake = local_forward_speed(state);
	printf("brake: before=%.3f after=%.3f\n",
		speed_before_brake, speed_after_brake);

	/* Reset while moving. */
	World_Respawn(world, &spawn);
	GmVec3 after_reset_pos = state->pos;
	float after_reset_speed = sqrtf(
		state->linVel.x * state->linVel.x +
		state->linVel.y * state->linVel.y +
		state->linVel.z * state->linVel.z);
	printf("respawn: pos=(%.3f %.3f %.3f) speed=%.3f\n",
		after_reset_pos.x, after_reset_pos.y, after_reset_pos.z,
		after_reset_speed);

	/* Reverse from rest. */
	GmVec3 reverse_start = state->pos;
	for (int i = 0; i < 250; ++i) {
		step_simulation(world, &brake);
		if (!state_is_finite(state))
			finite_ok = 0;
		if (fabsf(state->pos.x) > 82.0f || fabsf(state->pos.z) > 82.0f ||
			state->pos.y < -5.0f || state->pos.y > 80.0f)
			bounds_ok = 0;
		tick++;
	}
	float reverse_distance = state->pos.z - reverse_start.z;
	float reverse_speed = local_forward_speed(state);
	printf("reverse: dz=%.3f speed_z=%.3f\n",
		reverse_distance, reverse_speed);

	/* Drive forward for a longer run to catch numerical or wall issues. */
	World_Respawn(world, &spawn);
	for (int i = 0; i < 1200; ++i) {
		step_simulation(world, &accel);
		if (!state_is_finite(state))
			finite_ok = 0;
		if (fabsf(state->pos.x) > 82.0f || fabsf(state->pos.z) > 82.0f ||
			state->pos.y < -5.0f || state->pos.y > 80.0f)
			bounds_ok = 0;
		tick++;
	}
	printf("long run: pos=(%.3f %.3f %.3f) speed_z=%.3f\n",
		state->pos.x, state->pos.y, state->pos.z,
		local_forward_speed(state));

	int ok = 1;
	if (!finite_ok) { fprintf(stderr, "FAIL: non-finite state\n"); ok = 0; }
	if (!bounds_ok) { fprintf(stderr, "FAIL: out of arena bounds\n"); ok = 0; }
	if (forward_distance < 8.0f || forward_speed < 3.0f) {
		fprintf(stderr, "FAIL: throttle movement too small\n"); ok = 0;
	}
	if (fabsf(yaw_change) < 0.05f || lateral_change < 0.5f) {
		fprintf(stderr, "FAIL: steering had no effect\n"); ok = 0;
	}
	if (speed_after_brake > speed_before_brake - 2.0f) {
		fprintf(stderr, "FAIL: braking had no effect\n"); ok = 0;
	}
	if (horizontal_distance(&after_reset_pos, &start_pos) > 0.1f ||
		after_reset_speed > 0.5f) {
		fprintf(stderr, "FAIL: respawn did not reset car\n"); ok = 0;
	}
	if (reverse_distance > -1.0f || reverse_speed > -0.5f) {
		fprintf(stderr, "FAIL: reverse movement too small\n"); ok = 0;
	}
	printf("self-test %s (ticks=%d)\n", ok ? "PASS" : "FAIL", tick);
	World_Destroy(world);
	TmnfTrack_Unload(track);
	return ok ? 0 : 1;
}

/* ---- GUI --------------------------------------------------------------- */

typedef struct {
	Renderer *renderer;
	int keys[256];
	int reset_held;
	int quit;
} GuiState;

static void clear_keys(GuiState *gui)
{
	memset(gui->keys, 0, sizeof(gui->keys));
	gui->reset_held = 0;
}

static LRESULT CALLBACK window_proc(
	HWND window, UINT message, WPARAM wparam, LPARAM lparam)
{
	GuiState *gui = (GuiState *)GetWindowLongPtrA(window, GWLP_USERDATA);
	switch (message) {
	case WM_KEYDOWN:
		if (gui != NULL && wparam < 256)
			gui->keys[wparam] = 1;
		if (wparam == VK_ESCAPE) {
			if (gui != NULL)
				gui->quit = 1;
			PostQuitMessage(0);
		}
		return 0;
	case WM_KEYUP:
		if (gui != NULL && wparam < 256)
			gui->keys[wparam] = 0;
		return 0;
	case WM_KILLFOCUS:
		if (gui != NULL)
			clear_keys(gui);
		return 0;
	case WM_ACTIVATE:
		if (gui != NULL && LOWORD(wparam) == WA_INACTIVE)
			clear_keys(gui);
		return 0;
	case WM_ERASEBKGND:
		return 1;
	case WM_PAINT: {
		PAINTSTRUCT paint;
		HDC dc = BeginPaint(window, &paint);
		if (gui != NULL && gui->renderer != NULL)
			Renderer_Present(gui->renderer, dc);
		EndPaint(window, &paint);
		return 0;
	}
	case WM_DESTROY:
		if (gui != NULL)
			gui->quit = 1;
		PostQuitMessage(0);
		return 0;
	default:
		return DefWindowProcA(window, message, wparam, lparam);
	}
}

static int key_down(const GuiState *gui, int key)
{
	return gui->keys[key & 255] != 0;
}

static int run_gui(void)
{
	SetProcessDPIAware();
	/* Detach from the console so a double-click launch does not leave a
	 * console window (or terminal tab) around while the GUI runs. */
	FreeConsole();

	SyntheticAssets assets;
	char error[256] = { 0 };
	if (!SyntheticAssets_Ensure(&assets, error, sizeof(error))) {
		MessageBoxA(NULL, error, "TMNF-C Synthetic Drive",
			MB_ICONERROR | MB_OK);
		return 1;
	}

	TmnfTrack *track = TmnfTrack_Load(
		assets.track_path, assets.track_sha256);
	TmnfWorld *world = World_Create(track, assets.vehicle_path);
	GmIso4 spawn;
	SyntheticAssets_GetSpawnIso(&spawn);
	World_Respawn(world, &spawn);

	HINSTANCE instance = GetModuleHandleA(NULL);
	WNDCLASSA window_class;
	memset(&window_class, 0, sizeof(window_class));
	window_class.style = CS_HREDRAW | CS_VREDRAW | CS_OWNDC;
	window_class.lpfnWndProc = window_proc;
	window_class.hInstance = instance;
	window_class.hCursor = LoadCursorA(NULL, MAKEINTRESOURCEA(IDC_ARROW));
	window_class.hIcon = LoadIconA(NULL, MAKEINTRESOURCEA(IDI_APPLICATION));
	window_class.hbrBackground = NULL;
	window_class.lpszClassName = "TmnfSyntheticDriveWindow";
	if (!RegisterClassA(&window_class)) {
		MessageBoxA(NULL, "RegisterClass failed", "TMNF-C Synthetic Drive",
			MB_ICONERROR | MB_OK);
		World_Destroy(world);
		TmnfTrack_Unload(track);
		return 1;
	}

	DWORD style = WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX;
	RECT rect = { 0, 0, WINDOW_WIDTH, WINDOW_HEIGHT };
	AdjustWindowRectEx(&rect, style, FALSE, 0);
	GuiState gui;
	memset(&gui, 0, sizeof(gui));
	HWND window = CreateWindowExA(
		0, window_class.lpszClassName, "TMNF-C Synthetic Drive",
		style, CW_USEDEFAULT, CW_USEDEFAULT,
		rect.right - rect.left, rect.bottom - rect.top,
		NULL, NULL, instance, NULL);
	if (window == NULL) {
		MessageBoxA(NULL, "CreateWindowEx failed", "TMNF-C Synthetic Drive",
			MB_ICONERROR | MB_OK);
		World_Destroy(world);
		TmnfTrack_Unload(track);
		return 1;
	}
	SetWindowLongPtrA(window, GWLP_USERDATA, (LONG_PTR)&gui);
	ShowWindow(window, SW_SHOW);
	SetForegroundWindow(window);
	UpdateWindow(window);

	char render_error[256] = { 0 };
	gui.renderer = Renderer_Create(
		window, WINDOW_WIDTH, WINDOW_HEIGHT,
		render_error, sizeof(render_error));
	if (gui.renderer == NULL) {
		MessageBoxA(window, render_error, "TMNF-C Synthetic Drive",
			MB_ICONERROR | MB_OK);
		DestroyWindow(window);
		World_Destroy(world);
		TmnfTrack_Unload(track);
		return 1;
	}

	HANDLE frame_timer = CreateWaitableTimerExA(NULL, NULL,
		CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
	/* A NULL timer selects the Sleep(0) compatibility path below. This
	 * preserves frame pacing on older systems instead of falling back to a
	 * classic timer with the default ~15.6 ms resolution. */
	LARGE_INTEGER frequency;
	QueryPerformanceFrequency(&frequency);
	LARGE_INTEGER last_time;
	QueryPerformanceCounter(&last_time);
	double accumulator = 0.0;
	LARGE_INTEGER next_render = last_time;

	/* Draw one initial frame as soon as the window is visible. */
	Renderer_DrawFrame(gui.renderer, track, world,
		(float)World_GetTimerTick(world) / 1000.0f);
	{
		HDC dc = GetDC(window);
		Renderer_Present(gui.renderer, dc);
		ReleaseDC(window, dc);
	}

	while (!gui.quit) {
		MSG message;
		while (PeekMessageA(&message, NULL, 0, 0, PM_REMOVE)) {
			if (message.message == WM_QUIT) {
				gui.quit = 1;
				break;
			}
			TranslateMessage(&message);
			DispatchMessageA(&message);
		}
		if (gui.quit)
			break;

		LARGE_INTEGER now;
		QueryPerformanceCounter(&now);
		double elapsed =
			(double)(now.QuadPart - last_time.QuadPart) /
			(double)frequency.QuadPart;
		last_time = now;
		if (elapsed < 0.0)
			elapsed = 0.0;
		if (elapsed > 0.25)
			elapsed = 0.25;
		accumulator += elapsed * (double)SIM_TICKS_PER_SECOND;
		if (accumulator > (double)MAX_CATCHUP_TICKS)
			accumulator = (double)MAX_CATCHUP_TICKS;
		while (accumulator >= 1.0 && !gui.quit) {
			if (!key_down(&gui, 'R')) {
				gui.reset_held = 0;
			} else if (!gui.reset_held) {
				World_Respawn(world, &spawn);
				Renderer_ResetCamera(gui.renderer);
				gui.reset_held = 1;
			}
			TMNFRaceInputs input;
			set_inputs(
				&input,
				key_down(&gui, 'W') || key_down(&gui, VK_UP),
				key_down(&gui, 'S') || key_down(&gui, VK_DOWN),
				key_down(&gui, 'A') || key_down(&gui, VK_LEFT),
				key_down(&gui, 'D') || key_down(&gui, VK_RIGHT));
			step_simulation(world, &input);
			accumulator -= 1.0;
		}
		if (gui.quit)
			break;

		LARGE_INTEGER render_now;
		QueryPerformanceCounter(&render_now);
		if (render_now.QuadPart >= next_render.QuadPart) {
			Renderer_DrawFrame(gui.renderer, track, world,
				(float)World_GetTimerTick(world) / 1000.0f);
			HDC dc = GetDC(window);
			Renderer_Present(gui.renderer, dc);
			ReleaseDC(window, dc);
			next_render.QuadPart =
				render_now.QuadPart + frequency.QuadPart / 60;
		}
		LARGE_INTEGER wait_now;
		QueryPerformanceCounter(&wait_now);
		if (wait_now.QuadPart < next_render.QuadPart && frame_timer == NULL) {
			Sleep(0);
		} else if (wait_now.QuadPart < next_render.QuadPart) {
			LONGLONG remaining = next_render.QuadPart - wait_now.QuadPart;
			LARGE_INTEGER due;
			due.QuadPart = -(remaining * 10000000LL) / frequency.QuadPart;
			if (due.QuadPart == 0)
				due.QuadPart = -1;
			BOOL armed = SetWaitableTimerEx(
				frame_timer, &due, 0, NULL, NULL, NULL, 0);
			if (!armed)
				armed = SetWaitableTimer(frame_timer, &due, 0, NULL, NULL, FALSE);
			if (armed) {
				DWORD wait_result = MsgWaitForMultipleObjects(
					1, &frame_timer, FALSE, INFINITE, QS_ALLINPUT);
				if (wait_result == WAIT_FAILED)
					Sleep(0);
			} else {
				Sleep(0);
			}
		}
	}

	if (frame_timer != NULL)
		CloseHandle(frame_timer);
	Renderer_Destroy(gui.renderer);
	gui.renderer = NULL;
	if (IsWindow(window))
		DestroyWindow(window);
	World_Destroy(world);
	TmnfTrack_Unload(track);
	return 0;
}

int main(int argc, char **argv)
{
	if (argc > 1 && strcmp(argv[1], "--self-test") == 0)
		return run_self_test();
	if (argc > 1 && strcmp(argv[1], "--render-self-test") == 0) {
		char error[256] = { 0 };
		int ok = Renderer_RunSelfTest(error, sizeof(error));
		fprintf(ok ? stdout : stderr, "render-self-test: %s\n", error);
		return ok ? 0 : 1;
	}
	return run_gui();
}
