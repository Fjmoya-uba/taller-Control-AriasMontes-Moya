#pragma once
// Ad (por filas), Bu y By. Modelo TP2, Tustin a 50 Hz.
const float OBS_100[8] = {
    6.383339231e-01f, 1.091349536e-02f, -2.302848029e+01f, 1.788670377e-01f,
    3.506671019e-05f, 3.787877981e-03f, 1.280390047e-01f, 5.811470852e+00f
};
const float OBS_125[8] = {
    5.585866480e-01f, 1.038227184e-02f, -3.164271715e+01f, 1.214846979e-01f,
    3.335980872e-05f, 3.603499850e-03f, 1.704824360e-01f, 1.039617635e+01f
};
const float FILTRO_A = 9.399814328e-01f;
const float FILTRO_ACC = 3.000928359e-02f;
const float FILTRO_GYRO = 9.699907164e-03f;
