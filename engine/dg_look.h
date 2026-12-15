/* Head-look and stereoscopic 3D inputs shared between the tinkerglass backend
 * and the Doom engine.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef DG_LOOK_H
#define DG_LOOK_H

/* 1: yaw/pitch aim the view. 0: the stick turns and walks. */
extern int dg_look_head;
/* Degrees relative to the last recenter. Positive yaw looks right. */
extern float dg_yaw_delta;
/* Degrees, gravity-referenced. Positive pitch looks up. */
extern float dg_pitch_deg;
/* Next tic copies the current player angle into dg_yaw_base. */
extern int dg_recenter;
extern unsigned dg_yaw_base;
extern int dg_yaw_base_valid;

/* Stereoscopic 3D state. */
/* 1: render left/right eyes in 3D mode (default). 0: mono 2D. */
extern int dg_stereo_enabled;
/* Current render pass eye: -1 = left, 0 = mono/center, +1 = right. */
extern int dg_stereo_eye;
/* Interpupillary distance in Doom map units (1..10, default 4). */
extern int dg_stereo_ipd;
/* Set to 1 by R_RenderPlayerView when left-eye paletted buffer is ready. */
extern int dg_have_stereo_left;
/* Paletted 320x200 left-eye buffer captured during the first stereo pass. */
extern unsigned char dg_left_video_buf[];

#endif
