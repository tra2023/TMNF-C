#ifndef TMNF_GUI_RENDER_H
#define TMNF_GUI_RENDER_H

#include <stddef.h>

#include <windows.h>

#include "track.h"
#include "world.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Renderer Renderer;

Renderer *Renderer_Create(
	HWND window, int width, int height, char *error_buffer,
	size_t error_buffer_size);
void Renderer_Destroy(Renderer *renderer);
void Renderer_DrawFrame(
	Renderer *renderer, const TmnfTrack *track, const TmnfWorld *world,
	float elapsed_seconds);
void Renderer_Present(Renderer *renderer, HDC target_dc);
void Renderer_ResetCamera(Renderer *renderer);
/* Enables/disables the synthetic arena's decorative markings and panels.
 * Loaded GBX maps keep only their own meshes, car, shadow and HUD. */
void Renderer_SetSyntheticScene(Renderer *renderer, int synthetic);

/* Runs headless checks for clipping, depth testing, and rasterizer limits. */
int Renderer_RunSelfTest(char *error_buffer, size_t error_buffer_size);

#ifdef __cplusplus
}
#endif

#endif
