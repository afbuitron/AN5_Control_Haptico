// API C del puente del Novint Falcon (misma que usa Unity por P/Invoke en
// FalconNative.cs). Posiciones en metros, fuerzas en newtons, ejes del Falcon.
#pragma once

extern "C" {
bool falcon_init();
void falcon_set_force(double x, double y, double z);
void falcon_set_center_hold(int enabled, double x, double y, double z,
                            double stiffness, double damping,
                            double maxForce, double gravityCompN);
void falcon_update();
void falcon_get_pos(double* x, double* y, double* z);
unsigned int falcon_get_button_mask();
bool falcon_is_ready();
void falcon_shutdown();
}
