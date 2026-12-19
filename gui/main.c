#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <commdlg.h>
#include <shellapi.h>

#include "gbx_map.h"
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
	for (int i = 0; i < 200; ++i) {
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
	for (int i = 0; i < 100; ++i) {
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
	for (int i = 0; i < 150; ++i) {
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

/* ---- map session ------------------------------------------------------- */

typedef struct {
	SyntheticAssets assets;
	TmnfTrack *track;
	TmnfWorld *world;
	GmIso4 spawn;
	int synthetic_scene;
	char map_name[192];
} GameSession;

static void set_window_title(HWND window, const GameSession *session)
{
	char title[320];
	snprintf(title, sizeof(title), "TMNF-C Synthetic Drive - %s",
		session->synthetic_scene ? "Synthetic Arena" : session->map_name);
	SetWindowTextA(window, title);
}

static int session_load_map(
	GameSession *session, const char *path,
	char *error, size_t error_size)
{
	GbxMap map;
	if (!GbxMap_Load(path, session->assets.directory,
			session->assets.vehicle_path, &map, error, error_size))
		return 0;
	TmnfWorld *new_world = World_Create(map.track, map.vehicle_path);
	World_Respawn(new_world, &map.spawn);
	World_Destroy(session->world);
	TmnfTrack_Unload(session->track);
	session->world = new_world;
	session->track = map.track;
	session->spawn = map.spawn;
	session->synthetic_scene = 0;
	snprintf(session->map_name, sizeof(session->map_name), "%s",
		map.map_name);
	map.track = NULL;
	GbxMap_Unload(&map);
	return 1;
}

static int session_start_synthetic(GameSession *session)
{
	session->track = TmnfTrack_Load(
		session->assets.track_path, session->assets.track_sha256);
	session->world = World_Create(
		session->track, session->assets.vehicle_path);
	SyntheticAssets_GetSpawnIso(&session->spawn);
	World_Respawn(session->world, &session->spawn);
	session->synthetic_scene = 1;
	snprintf(session->map_name, sizeof(session->map_name), "Synthetic Arena");
	return 1;
}

static int session_ensure_map(
	GameSession *session, const char *map_path,
	char *error, size_t error_size)
{
	GbxMap map;
	if (!GbxMap_Load(map_path, session->assets.directory,
			session->assets.vehicle_path, &map, error, error_size))
		return 0;
	session->track = map.track;
	session->world = World_Create(session->track, map.vehicle_path);
	World_Respawn(session->world, &map.spawn);
	session->spawn = map.spawn;
	session->synthetic_scene = 0;
	snprintf(session->map_name, sizeof(session->map_name), "%s",
		map.map_name);
	map.track = NULL;
	GbxMap_Unload(&map);
	return 1;
}

static void session_destroy(GameSession *session)
{
	if (session->world != NULL)
		World_Destroy(session->world);
	if (session->track != NULL)
		TmnfTrack_Unload(session->track);
	session->world = NULL;
	session->track = NULL;
}

static float local_lateral_speed(const CHmsStateDyna *state)
{
	return state->linVel.x * state->rot.m[0] +
		state->linVel.y * state->rot.m[3] +
		state->linVel.z * state->rot.m[6];
}

static int run_handling_test(void)
{
	GameSession session;
	memset(&session, 0, sizeof(session));
	char error[256] = { 0 };
	if (!SyntheticAssets_Ensure(&session.assets, error, sizeof(error))) {
		fprintf(stderr, "handling-test: %s\n", error);
		return 1;
	}
	session_start_synthetic(&session);
	GmIso4 flat_spawn;
	memset(&flat_spawn, 0, sizeof(flat_spawn));
	static const float facing_x[9] = {
		0, 0, 1, 0, 1, 0, -1, 0, 0,
	};
	memcpy(flat_spawn.m, facing_x, sizeof(flat_spawn.m));
	flat_spawn.t[0] = -50.0f;
	flat_spawn.t[1] = SYNTHETIC_VEHICLE_SPAWN_CLEARANCE;
	flat_spawn.t[2] = -50.0f;
	World_Respawn(session.world, &flat_spawn);
	const CHmsStateDyna *state = World_GetPlayerState(session.world);
	TMNFRaceInputs input;
	set_inputs(&input, 0, 0, 0, 0);
	for (int i = 0; i < 100; ++i)
		step_simulation(session.world, &input);
	set_inputs(&input, 1, 0, 0, 0);
	for (int i = 0; i < 300; ++i)
		step_simulation(session.world, &input);
	printf("entry: speed=%.2f\n", local_forward_speed(state));
	set_inputs(&input, 1, 0, 0, 1);
	float previous_yaw = heading_yaw(state);
	for (int i = 0; i < 200; ++i) {
		step_simulation(session.world, &input);
		float yaw = heading_yaw(state);
		float delta = yaw - previous_yaw;
		while (delta > 3.14159265f) delta -= 6.2831853f;
		while (delta < -3.14159265f) delta += 6.2831853f;
		if ((i + 1) % 25 == 0) {
			printf("steer %d: pos=(%.1f %.2f %.1f) fwd=%.2f lat=%.2f yaw=%.2f rate=%.2f\n",
				i + 1, state->pos.x, state->pos.y, state->pos.z,
				local_forward_speed(state),
				local_lateral_speed(state), yaw, delta * 100.0f);
		}
		previous_yaw = yaw;
	}
	session_destroy(&session);
	return 0;
}

static int run_map_test(const char *path)
{
	GameSession session;
	memset(&session, 0, sizeof(session));
	char error[256] = { 0 };
	if (!SyntheticAssets_Ensure(
			&session.assets, error, sizeof(error))) {
		fprintf(stderr, "map-test: %s\n", error);
		return 1;
	}
	if (!session_ensure_map(&session, path, error, sizeof(error))) {
		fprintf(stderr, "map-test: %s\n", error);
		return 1;
	}
	printf("map: %s faces=%u\n", session.map_name,
		session.track->meshes[0].face_count);
	TMNFRaceInputs input;
	set_inputs(&input, 0, 0, 0, 0);
	const CHmsStateDyna *state = World_GetPlayerState(session.world);
	if (getenv("TMNF_AUTOPILOT") != NULL) {
		static const float waypoints[][2] = {
			{ 208, 688 }, { 240, 688 }, { 272, 720 }, { 304, 752 },
			{ 336, 752 }, { 368, 752 }, { 400, 752 }, { 432, 720 },
			{ 464, 688 }, { 496, 688 }, { 528, 688 }, { 560, 688 },
			{ 592, 688 }, { 624, 688 }, { 656, 688 }, { 688, 688 },
			{ 720, 688 }, { 752, 688 }, { 784, 688 }, { 816, 688 },
			{ 848, 688 }, { 880, 688 }, { 912, 688 }, { 944, 688 },
			{ 968, 680 }, { 976, 656 }, { 976, 624 }, { 976, 592 },
			{ 976, 560 }, { 976, 528 }, { 976, 496 }, { 976, 464 },
			{ 976, 432 }, { 976, 400 }, { 976, 368 }, { 976, 336 },
			{ 976, 304 }, { 976, 272 }, { 976, 240 }, { 976, 208 },
			{ 968, 184 }, { 944, 176 }, { 912, 176 }, { 880, 176 },
			{ 848, 176 }, { 816, 176 }, { 784, 176 }, { 752, 176 },
			{ 720, 176 }, { 688, 176 }, { 656, 176 }, { 624, 176 },
			{ 592, 176 }, { 560, 176 }, { 528, 176 }, { 464, 176 },
			{ 432, 176 }, { 400, 176 }, { 368, 176 }, { 336, 176 },
			{ 304, 176 }, { 272, 176 }, { 240, 176 }, { 208, 176 },
			{ 176, 176 }, { 144, 176 }, { 112, 176 }, { 80, 176 },
			{ 48, 176 }, { 16, 176 },
		};
		unsigned next_wp = 0;
		int tick_counter = 1;
		float min_up = 1.0f;
		float max_speed = 0.0f;
		for (int i = 0; i < 5000 && next_wp < sizeof(waypoints) / sizeof(waypoints[0]); ++i) {
			float dx = waypoints[next_wp][0] - state->pos.x;
			float dz = waypoints[next_wp][1] - state->pos.z;
			float dist = sqrtf(dx * dx + dz * dz);
			while (dist < 18.0f && next_wp + 1 < sizeof(waypoints) / sizeof(waypoints[0])) {
				next_wp++;
				dx = waypoints[next_wp][0] - state->pos.x;
				dz = waypoints[next_wp][1] - state->pos.z;
				dist = sqrtf(dx * dx + dz * dz);
			}
			float desired = atan2f(dx, dz);
			float error = desired - heading_yaw(state);
			while (error > 3.14159265f) error -= 6.2831853f;
			while (error < -3.14159265f) error += 6.2831853f;
			float steer_cmd = error * 2.5f;
			if (steer_cmd > 1.0f) steer_cmd = 1.0f;
			if (steer_cmd < -1.0f) steer_cmd = -1.0f;
			float fwd = local_forward_speed(state);
			set_inputs(&input, 1, 0, 0, 0);
			if (fabsf(error) > 0.35f && fwd > 20.0f) {
				set_inputs(&input, 0, 1, 0, 0);
			}
			input.steer_analog = steer_cmd;
			input.steer_analog_time = (uint32_t)tick_counter++;
			step_simulation(session.world, &input);
			if (state->rot.m[4] < min_up) min_up = state->rot.m[4];
			if (fwd > max_speed) max_speed = fwd;
			if ((i + 1) % 100 == 0) {
				printf("auto %d: wp=%u pos=(%.1f %.1f %.1f) fwd=%.1f up=%.2f err=%.2f\n",
					i + 1, next_wp, state->pos.x, state->pos.y, state->pos.z,
					fwd, state->rot.m[4], error);
			}
		}
		printf("auto end: wp=%u/%u pos=(%.1f %.1f %.1f) fwd=%.1f min_up=%.2f max_speed=%.1f\n",
			next_wp, (unsigned)(sizeof(waypoints) / sizeof(waypoints[0])),
			state->pos.x, state->pos.y, state->pos.z,
			local_forward_speed(state), min_up, max_speed);
		session_destroy(&session);
		return 0;
	}
	for (int i = 0; i < 100; ++i)
		step_simulation(session.world, &input);
	int finite = state_is_finite(state);
	printf("settled: pos=(%.3f %.3f %.3f) finite=%d\n",
		state->pos.x, state->pos.y, state->pos.z, finite);
	set_inputs(&input, 1, 0, 0, 0);
	float min_up = 1.0f;
	for (int i = 0; i < 1500; ++i) {
		step_simulation(session.world, &input);
		if (state->rot.m[4] < min_up)
			min_up = state->rot.m[4];
		if ((i + 1) % 100 == 0) {
			printf("drive %d: pos=(%.2f %.2f %.2f) fwd=%.2f up=%.2f\n",
				i + 1, state->pos.x, state->pos.y, state->pos.z,
				local_forward_speed(state), state->rot.m[4]);
		}
	}
	finite = finite && state_is_finite(state);
	printf("throttle: pos=(%.3f %.3f %.3f) finite=%d min_up=%.2f\n",
		state->pos.x, state->pos.y, state->pos.z, finite, min_up);
	session_destroy(&session);
	return finite ? 0 : 1;
}

/* ---- GUI --------------------------------------------------------------- */

typedef struct {
	Renderer *renderer;
	int keys[256];
	int reset_held;
	int quit;
	int request_open;
	int load_requested;
	char pending_map_path[1024];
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
		} else if (gui != NULL && wparam == 'O' &&
			(GetKeyState(VK_CONTROL) & 0x8000) != 0) {
			gui->request_open = 1;
		}
		return 0;
	case WM_DROPFILES: {
		HDROP drop = (HDROP)wparam;
		if (gui != NULL) {
			if (DragQueryFileA(drop, 0, gui->pending_map_path,
					(DWORD)sizeof(gui->pending_map_path)) > 0)
				gui->load_requested = 1;
		}
		DragFinish(drop);
		return 0;
	}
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

static int run_gui(const char *initial_map)
{
	SetProcessDPIAware();
	/* Detach from the console so a double-click launch does not leave a
	 * console window (or terminal tab) around while the GUI runs. */
	FreeConsole();

	GameSession session;
	memset(&session, 0, sizeof(session));
	char error[256] = { 0 };
	if (!SyntheticAssets_Ensure(
			&session.assets, error, sizeof(error))) {
		MessageBoxA(NULL, error, "TMNF-C Synthetic Drive",
			MB_ICONERROR | MB_OK);
		return 1;
	}
	if (initial_map != NULL) {
		if (!session_ensure_map(&session, initial_map,
				error, sizeof(error))) {
			char message[512];
			snprintf(message, sizeof(message),
				"Could not load map:\n%s\n\n%s",
				initial_map, error);
			MessageBoxA(NULL, message, "TMNF-C Synthetic Drive",
				MB_ICONERROR | MB_OK);
		}
	}
	if (session.track == NULL)
		session_start_synthetic(&session);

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
		session_destroy(&session);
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
		session_destroy(&session);
		return 1;
	}
	SetWindowLongPtrA(window, GWLP_USERDATA, (LONG_PTR)&gui);
	DragAcceptFiles(window, TRUE);
	set_window_title(window, &session);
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
		session_destroy(&session);
		return 1;
	}
	Renderer_SetSyntheticScene(gui.renderer, session.synthetic_scene);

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
	Renderer_DrawFrame(gui.renderer, session.track, session.world,
		(float)World_GetTimerTick(session.world) / 1000.0f);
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

		if (gui.request_open) {
			gui.request_open = 0;
			char path[1024];
			memset(path, 0, sizeof(path));
			OPENFILENAMEA dialog;
			memset(&dialog, 0, sizeof(dialog));
			dialog.lStructSize = sizeof(dialog);
			dialog.hwndOwner = window;
			dialog.lpstrFilter =
				"TrackMania maps (*.Gbx;*.gbx)\0*.Gbx;*.gbx\0"
				"All files (*.*)\0*.*\0";
			dialog.lpstrFile = path;
			dialog.nMaxFile = (DWORD)sizeof(path);
			dialog.lpstrTitle = "Open TrackMania map";
			dialog.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST |
				OFN_NOCHANGEDIR;
			if (GetOpenFileNameA(&dialog)) {
				snprintf(gui.pending_map_path,
					sizeof(gui.pending_map_path), "%s", path);
				gui.load_requested = 1;
			}
		}
		if (gui.load_requested) {
			gui.load_requested = 0;
			char load_error[256] = { 0 };
			if (session_load_map(&session, gui.pending_map_path,
					load_error, sizeof(load_error))) {
				Renderer_SetSyntheticScene(gui.renderer,
					session.synthetic_scene);
				Renderer_ResetCamera(gui.renderer);
				set_window_title(window, &session);
				gui.reset_held = 0;
				accumulator = 0.0;
				LARGE_INTEGER reload_now;
				QueryPerformanceCounter(&reload_now);
				next_render = reload_now;
			} else {
				MessageBoxA(window, load_error,
					"TMNF-C Synthetic Drive",
					MB_ICONERROR | MB_OK);
			}
		}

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
				World_Respawn(session.world, &session.spawn);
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
			step_simulation(session.world, &input);
			accumulator -= 1.0;
		}
		if (gui.quit)
			break;

		LARGE_INTEGER render_now;
		QueryPerformanceCounter(&render_now);
		if (render_now.QuadPart >= next_render.QuadPart) {
			Renderer_DrawFrame(gui.renderer, session.track, session.world,
				(float)World_GetTimerTick(session.world) / 1000.0f);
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
	session_destroy(&session);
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
	if (argc > 1 && strcmp(argv[1], "--handling-test") == 0)
		return run_handling_test();
	if (argc > 2 && strcmp(argv[1], "--map-test") == 0)
		return run_map_test(argv[2]);
	return run_gui(argc > 1 ? argv[1] : NULL);
}
