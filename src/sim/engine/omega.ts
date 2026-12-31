/**
 * The Wright omega function, `w + ln w = l`: the closed form of a junction
 * with a series resistance (core/README.md, LEDs point 18). The core's
 * `core/src/devices/omega.rs` is the same algorithm on the same table.
 */

/** `omega(-7 + k / 4)`, a seed: eight digits are far more than one correction needs. */
const SEED = [
  9.11051572e-04, 1.16951106e-03, 1.50118395e-03, 1.92673824e-03, 2.47263071e-03, 3.17269879e-03,
  4.07017138e-03, 5.22019670e-03, 6.69300050e-03, 8.57780007e-03, 1.09876034e-02, 1.40650116e-02,
  1.79891028e-02, 2.29833924e-02, 2.93247118e-02, 3.73526057e-02, 4.74784910e-02, 6.01933527e-02,
  7.60722134e-02, 9.57731286e-02, 1.20028239e-01, 1.49624755e-01, 1.85374918e-01, 2.28076069e-01,
  2.78464543e-01, 3.37169502e-01, 4.04673849e-01, 4.81288466e-01, 5.67143290e-01, 6.62195081e-01,
  7.66248608e-01, 8.78986144e-01, 1.00000000e+00, 1.12882380e+00, 1.26495972e+00, 1.40790045e+00,
  1.55714560e+00, 1.71221320e+00, 1.87264704e+00, 2.03802084e+00, 2.20794003e+00, 2.38204193e+00,
  2.55999478e+00, 2.74149618e+00, 2.92627106e+00, 3.11406958e+00, 3.30466492e+00, 3.49785117e+00,
  3.69344136e+00, 3.89126556e+00, 4.09116920e+00, 4.29301153e+00, 4.49666417e+00, 4.70200994e+00,
  4.90894163e+00, 5.11736110e+00, 5.32717830e+00, 5.53831051e+00, 5.75068161e+00, 5.96422147e+00,
  6.17886535e+00, 6.39455340e+00, 6.61123024e+00, 6.82884452e+00, 7.04734855e+00, 7.26669801e+00,
  7.48685163e+00, 7.70777096e+00, 7.92942010e+00, 8.15176547e+00, 8.37477570e+00, 8.59842137e+00,
  8.82267490e+00, 9.04751038e+00, 9.27290346e+00, 9.49883124e+00, 9.72527213e+00, 9.95220579e+00,
  1.01796130e+01, 1.04074756e+01, 1.06357765e+01, 1.08644995e+01, 1.10936290e+01, 1.13231506e+01,
  1.15530505e+01, 1.17833154e+01, 1.20139329e+01, 1.22448912e+01, 1.24761789e+01, 1.27077852e+01,
  1.29396999e+01, 1.31719132e+01, 1.34044158e+01, 1.36371987e+01, 1.38702535e+01, 1.41035719e+01,
  1.43371462e+01,
];
const SEED_HI = 17;

/** `W0(y) / y` for `0 <= y <= e^-7`; the first dropped term is under 2e-17 of the sum. */
export function lambertRatio(y: number): number {
  return 1 - y * (1 - y * (1.5 - y * (8 / 3 - y * (125 / 24 - y * 10.8))));
}

/**
 * `omega(l)` for `l >= -7`, to rounding: a cubic through the table (an
 * asymptotic form above it), then one step of the fourth-order correction of
 * Fritsch, Shafer and Crowley.
 */
export function wrightOmega(l: number): number {
  let w: number;
  if (l < SEED_HI) {
    const x = (l + 7) * 4;
    const k = Math.min(Math.floor(x), SEED.length - 2);
    const t = x - k;
    const a = SEED[k]!;
    const b = SEED[k + 1]!;
    const da = (0.25 * a) / (1 + a);
    const db = (0.25 * b) / (1 + b);
    const d = b - a;
    w = a + t * (da + t * (3 * d - 2 * da - db + t * (da + db - 2 * d)));
  } else {
    const g = Math.log(l);
    w = l - g + g / l + (g * (g - 2)) / (2 * l * l);
  }
  const z = l - w - Math.log(w);
  const p = 1 + w;
  const q = 2 * p * (p + z * (2 / 3));
  return w * (1 + (z / p) * ((q - z) / (q - 2 * z)));
}
