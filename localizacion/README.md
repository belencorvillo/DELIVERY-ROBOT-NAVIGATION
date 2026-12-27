# Localización — EKF

Interfaz: `[Xk, Pk] = ekf_paso(Xk_1, Pk_1, delta_odo, z_balizas, cfg, params)`

- La función ekf_paso realiza una iteración (k-1 -> k) del Filtro Extendido de Kalman.
- Se tomacomo referencia para la función el código propuesto en Moodle (`https://moodle.upm.es/titulaciones/oficiales/mod/resource/view.php?id=65951`)

- **Entradas**:
    - Xk_1       estado anterior 3x1: [x; y; theta] (m, rad).
    - Pk_1       covarianza anterior 3x3.
    - delta_odo  incremento odométrico 2x1: [d; giro] (m, rad).
    - z_balizas  struct de Apolo (.id, .distance, .angle).
    - cfg        struct de config_urbanizacion() (.balizas, .robot.laser_pos).
    - params     struct con la calibración de odometría (.cd, .cb), sens (.R)
 
- **Modelo de observación nuevo**: distancia + ángulo a cada baliza visible de `z.balizas` (posiciones en `cfg.balizas`), teniendo en cuenta que el
  láser está en `cfg.robot.laser_pos`. H(k) se apila según las balizas que se vean.

- Se **descartan medidas** con la distancia de Mahalanobis.