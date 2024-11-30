/*
* Copyright (c) 2022 Jonathan Hahn
* SPDX-License-Identifier: Apache-2.0
*/

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include <errno.h>
#include <time.h>
#include <SDL.h>

// #define JOYSTICK_HALF_RANGE 32768.0f

struct joystick_rc_data {
    SDL_Joystick *joystick0;
};

struct Command {
    float roll; // -1.0 to 1.0
    float pitch; // -1.0 to 1.0
    float yaw; // -1.0 to 1.0
    float thrust; // 0.0 to 1.0
    float armed; // disable outputs if false
};

struct Command command;

struct joystick_rc_data g_data;

int joystick_rc_init(void) {
    struct joystick_rc_data *data = &g_data;

    if (SDL_Init(SDL_INIT_JOYSTICK) < 0 ) {
		return -ECANCELED;
	}

    if (SDL_NumJoysticks() < 1) {
        printf("No joystick available.\n");
        return -EIO;
    }

    data->joystick0 = SDL_JoystickOpen(0);

	if (data->joystick0 == NULL) {
        printf("Opening Joystick failed.\n");
		return -EIO;
	}

    const char * joystick_name = SDL_JoystickName(data->joystick0);

    printf("Connected with joystick: %s\n", joystick_name);
    int num_axis = SDL_JoystickNumAxes(data->joystick0);
    printf("%d", num_axis);
    if (strcmp(joystick_name, "OpenTX Jumper TLite Joystick") != 0) {
        printf("WARNING: Only tested for OpenTX Jumper TLite Joystick, you are using another joystick!!");
    }

    return 0;
}
#define SDL_JOYSTICK_AXIS_RANGE ((float)(SDL_JOYSTICK_AXIS_MAX - SDL_JOYSTICK_AXIS_MIN))
#define SDL_JOYSTICK_AXIS_HALF_RANGE ((SDL_JOYSTICK_AXIS_RANGE + 1) / 2.0f)
#define PWM_RANGE (1000)
#define PWM_MIN (1000)
void joystick_rc_update(void) {
    struct Command *rc_val = &command;
    struct joystick_rc_data *data = &g_data;

    if (data->joystick0 == NULL) {
        rc_val->roll = 1500;
        rc_val->pitch = 1500;
        rc_val->thrust = 1000;
        rc_val->yaw = 1500;
        rc_val->armed = 1600;
        //printf("bla\n");
        return;
    }

    SDL_JoystickUpdate();

    // rc_val->roll   = SDL_JoystickGetAxis(data->joystick0, 0) / JOYSTICK_HALF_RANGE;
    // rc_val->pitch  = -SDL_JoystickGetAxis(data->joystick0, 1) / JOYSTICK_HALF_RANGE;
    // rc_val->thrust = 0.5f * (SDL_JoystickGetAxis(data->joystick0, 2) / JOYSTICK_HALF_RANGE + 1.0f);
    // rc_val->yaw    = SDL_JoystickGetAxis(data->joystick0, 3) / JOYSTICK_HALF_RANGE;

    rc_val->roll   = ((SDL_JoystickGetAxis(data->joystick0, 0)  + SDL_JOYSTICK_AXIS_HALF_RANGE) / SDL_JOYSTICK_AXIS_RANGE * PWM_RANGE) + PWM_MIN;
    rc_val->pitch   = ((SDL_JoystickGetAxis(data->joystick0, 1)  + SDL_JOYSTICK_AXIS_HALF_RANGE) / SDL_JOYSTICK_AXIS_RANGE * PWM_RANGE) + PWM_MIN;
    // rc_val->thrust = 0.5f * (SDL_JoystickGetAxis(data->joystick0, 2) / JOYSTICK_HALF_RANGE + 1.0f);
    rc_val->thrust   = ((SDL_JoystickGetAxis(data->joystick0, 2)  + SDL_JOYSTICK_AXIS_HALF_RANGE) / SDL_JOYSTICK_AXIS_RANGE * PWM_RANGE) + PWM_MIN;
    rc_val->yaw   = ((SDL_JoystickGetAxis(data->joystick0, 3)  + SDL_JOYSTICK_AXIS_HALF_RANGE) / SDL_JOYSTICK_AXIS_RANGE * PWM_RANGE) + PWM_MIN;

    // rc_val->armed = 1600;
    rc_val->armed = ((SDL_JoystickGetAxis(data->joystick0, 4)  + SDL_JOYSTICK_AXIS_HALF_RANGE) / SDL_JOYSTICK_AXIS_RANGE * PWM_RANGE) + PWM_MIN;

    //((SDL_JoystickGetAxis(data->joystick0, 4)));/*   + SDL_JOYSTICK_AXIS_HALF_RANGE) / SDL_JOYSTICK_AXIS_RANGE * PWM_RANGE) + PWM_MIN; */
    // rc_val->armed = SDL_JoystickGetAxis(data->joystick0, 4) / JOYSTICK_HALF_RANGE;
    // rc_val->armed = 0.8;
    // rc_val->roll   = 1;
    // rc_val->pitch  = 2;
    // rc_val->thrust = 3;
    // rc_val->yaw    = 4;
    // rc_val->armed  = true;
}



