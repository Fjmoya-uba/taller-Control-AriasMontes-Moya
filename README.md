# TP3 · Control del sistema Ball and Beam

Taller de Control — Grupo 1 (Arias Montes y Moya).

El material del trabajo está en [TP3/](TP3/). Para empezar por el informe, la [versión LaTeX más desarrollada](TP3/latex/backup.tex) reúne el modelado de la planta, el diseño del observador y los ensayos de regulación, seguimiento de referencias y acción integral.

| Tema | Diseño en MATLAB | Implementación en Arduino |
| --- | --- | --- |
| Observador de estados | [observador_completo.m](TP3/Matlab/observador_completo.m) | [Observador completo](TP3/Arduino/observador_completo/) |
| Regulación sin referencia | [controlador_sin_referencia.m](TP3/Matlab/controlador_sin_referencia.m) | [Regulador](TP3/Arduino/control_sin_referencia/) y [variante simplificada](TP3/Arduino/control_sin_ref_simplificado/) |
| Seguimiento de referencias | [controlador_con_referencia.m](TP3/Matlab/controlador_con_referencia.m) | [Controlador con referencia](TP3/Arduino/controlador_con_referencia/) y [variante simplificada](TP3/Arduino/control_con_ref_simplificado/) |
| Control con acción integral | [controlador_integral.m](TP3/Matlab/controlador_integral.m) | [Controlador integral](TP3/Arduino/controlador_integral/) |

## Mediciones y gráficos

- [Mediciones de los ensayos](TP3/Matlab/Mediciones/) en archivos `.mat`, identificados por tipo de ensayo y número.
- [Figuras de los ensayos](TP3/Matlab/Imagenes/) en formatos PNG y EPS.
- [graficar_mediciones.m](TP3/Matlab/graficar_mediciones.m) permite abrir una medición en MATLAB y elegir las señales que se quieren visualizar.

## Antecedentes

- [TP2](TP2/) contiene la identificación de la planta y el control básico.
- [Práctica 7](Practica7/) contiene los ensayos previos del observador.
- [Práctica 8](Practica8/) contiene el desarrollo previo del control por realimentación de estados.
