+++
title = "Cuaterniones duales en Rust con static-math"
date = 2026-12-01
description = "Qué son los cuaterniones duales, por qué son tan cómodos para representar movimientos rígidos y cómo están implementados en mi crate static-math."
[taxonomies]
categories = ["article"]
tags = ["Rust", "Robótica", "Matemática"]
+++

En robótica vivimos rodeados de transformaciones rígidas: dónde está la cámara
respecto al robot, dónde está la pinza respecto a la base, cómo se mueve un
eslabón respecto al anterior. La herramienta clásica es la matriz homogénea de
$4 \times 4$, pero tiene 16 números para describir algo que tiene solo 6 grados
de libertad, y cuando la querés interpolar o renormalizar empiezan los dolores
de cabeza.

Los **cuaterniones duales** son una alternativa muy elegante: 8 números,
composición con un simple producto, inversa con una conjugación y una
interpolación que sigue un movimiento "de tornillo" natural. En este post hago
una introducción breve a la matemática y después muestro cómo los implementé en
[static-math](https://github.com/elsuizo/static-math), mi crate de álgebra
lineal con tipos de tamaño fijo (y que funciona en `no_std`).

## Números duales

Un número dual es de la forma

$$
\hat{a} = a + \varepsilon\, b, \qquad \varepsilon^2 = 0,\ \varepsilon \neq 0
$$

donde $a$ es la parte real y $b$ la parte dual. El símbolo $\varepsilon$ se
parece al $i$ de los complejos, pero en lugar de $i^2 = -1$ cumple que
$\varepsilon^2 = 0$. De ahí sale el producto:

$$
(a + \varepsilon b)(c + \varepsilon d) = ac + \varepsilon\,(ad + bc)
$$

Una propiedad muy linda (que es la base de la diferenciación automática) es que
al evaluar una función suave en un número dual, la parte dual "arrastra" la
derivada:

$$
f(a + \varepsilon b) = f(a) + \varepsilon\, b\, f'(a)
$$

## Repaso rápido de cuaterniones

Un cuaternión $q = q_0 + \mathbf{q}$ tiene una parte escalar $q_0$ y una parte
vectorial $\mathbf{q} \in \mathbb{R}^3$. El producto (que **no** es conmutativo) es

$$
p\,q = \big(p_0 q_0 - \mathbf{p}\cdot\mathbf{q},\ \ p_0\,\mathbf{q} + q_0\,\mathbf{p} + \mathbf{p}\times\mathbf{q}\big)
$$

el conjugado es $q^* = q_0 - \mathbf{q}$ y, si $\|q\| = 1$, la inversa es
simplemente $q^{-1} = q^*$. Una rotación de ángulo $\theta$ alrededor del eje
unitario $\mathbf{n}$ se escribe como

$$
r = \cos\tfrac{\theta}{2} + \sin\tfrac{\theta}{2}\,\mathbf{n}
$$

y rota un vector $\mathbf{v}$ (visto como cuaternión puro) haciendo $r\,\mathbf{v}\,r^*$.

## Cuaterniones duales

Ahora combinamos las dos ideas: un cuaternión dual es un número dual cuyos
"coeficientes" son cuaterniones

$$
\sigma = q_r + \varepsilon\, q_d
$$

con $q_r$ la **parte real** y $q_d$ la **parte dual**. Usando
$\varepsilon^2 = 0$ el producto queda

$$
\sigma_1\,\sigma_2 = q_{r_1} q_{r_2} + \varepsilon\,\big(q_{r_1} q_{d_2} + q_{d_1} q_{r_2}\big)
$$

Como tenemos dos estructuras (número dual y cuaternión), hay **tres
conjugados** distintos:

$$
\begin{aligned}
\sigma^* &= q_r^* + \varepsilon\, q_d^* && \text{(conjugado de cuaternión)}\\
\bar{\sigma} &= q_r - \varepsilon\, q_d && \text{(conjugado de número dual)}\\
\bar{\sigma}^* &= q_r^* - \varepsilon\, q_d^* && \text{(conjugado combinado)}
\end{aligned}
$$

Un cuaternión dual es **unitario** cuando $\sigma\,\sigma^* = 1$, lo que se
traduce en dos condiciones:

$$
\|q_r\| = 1, \qquad q_r^*\, q_d + q_d^*\, q_r = 0
$$

Son 8 números con 2 restricciones: quedan exactamente los 6 grados de libertad
de un movimiento rígido.

## Representando movimientos rígidos

Una transformación que primero rota con el cuaternión unitario $r$ y después
traslada con el vector $\mathbf{t}$ se codifica como

$$
\sigma = r + \varepsilon\, \frac{1}{2}\, \mathbf{t}\, r
$$

y para recuperar la traslación alcanza con

$$
\mathbf{t} = 2\, q_d\, q_r^*
$$

Lo mejor de todo es lo que pasa al operar:

- **Componer** transformaciones es multiplicar: $\sigma_{ac} = \sigma_{ab}\,\sigma_{bc}$.
- **Invertir** una transformación unitaria es conjugar: $\sigma^{-1} = \sigma^*$.
- **Renormalizar** después de acumular errores numéricos es dividir por $\|q_r\|$,
  mucho más barato que reortogonalizar una matriz de rotación.

Para **transformar un punto** $\mathbf{p}$ lo escribimos como el cuaternión dual
$1 + \varepsilon\,\mathbf{p}$ y usamos el conjugado combinado:

$$
1 + \varepsilon\,\mathbf{p}' = \sigma\,(1 + \varepsilon\,\mathbf{p})\,\bar{\sigma}^*
\quad\Longrightarrow\quad
\mathbf{p}' = r\,\mathbf{p}\,r^* + \mathbf{t}
$$

## El tornillo: teorema de Chasles

El teorema de Chasles dice que cualquier movimiento rígido se puede ver como un
**movimiento de tornillo**: una rotación de ángulo $\theta$ alrededor de una
recta, combinada con un desplazamiento $d$ a lo largo de esa misma recta. La
recta se describe con coordenadas de Plücker $(\mathbf{l}, \mathbf{m})$: una
dirección unitaria $\mathbf{l}$ y un momento $\mathbf{m} = \mathbf{p}\times\mathbf{l}$
(con $\mathbf{p}$ cualquier punto de la recta).

Juntando todo en un **ángulo dual** $\hat{\theta} = \theta + \varepsilon\, d$ y
un **eje dual** $\hat{\mathbf{l}} = \mathbf{l} + \varepsilon\,\mathbf{m}$, el
cuaternión dual se ve igualito a un cuaternión de rotación:

$$
\sigma = \cos\frac{\hat{\theta}}{2} + \sin\frac{\hat{\theta}}{2}\,\hat{\mathbf{l}}
$$

Y si expandimos con la regla $f(a + \varepsilon b) = f(a) + \varepsilon\,b\,f'(a)$:

$$
\sigma =
\underbrace{\cos\tfrac{\theta}{2} + \sin\tfrac{\theta}{2}\,\mathbf{l}}_{q_r}
\; + \; \varepsilon\,
\underbrace{\Big(-\tfrac{d}{2}\sin\tfrac{\theta}{2} + \sin\tfrac{\theta}{2}\,\mathbf{m} + \tfrac{d}{2}\cos\tfrac{\theta}{2}\,\mathbf{l}\Big)}_{q_d}
$$

Esta forma hace que la **potencia** sea trivial: elevar a $\tau$ es escalar el
ángulo dual,

$$
\sigma^{\tau} = \cos\frac{\tau\hat{\theta}}{2} + \sin\frac{\tau\hat{\theta}}{2}\,\hat{\mathbf{l}}
$$

y con eso sale la **interpolación lineal de tornillo** (ScLERP), la versión
"rígida" del SLERP de cuaterniones:

$$
\operatorname{ScLERP}(\sigma_0, \sigma_1; \tau) = \sigma_0\,\big(\sigma_0^{-1}\,\sigma_1\big)^{\tau}, \qquad \tau \in [0, 1]
$$

Rota y avanza a velocidad constante a lo largo del tornillo que lleva de
$\sigma_0$ a $\sigma_1$, sin las deformaciones que aparecen cuando interpolamos
rotación y traslación por separado.

## La implementación en Rust

### El tipo

Un `DualQuaternion<T>` son dos `Quaternion<T>` y una bandera que recuerda si ya
sabemos que es unitario (para ahorrarnos trabajo en `inverse` y `normalize`):

```rust
#[derive(Copy, Debug, Clone, PartialEq)]
pub struct DualQuaternion<T> {
    /// the real part
    q_real: Quaternion<T>,
    /// the dual part
    q_dual: Quaternion<T>,
    /// normalized flag
    normalized: bool,
}
```

Todo es genérico sobre `T` usando los traits de `num`, así que funciona con
`f32` y `f64`, y como no hay allocaciones también corre en un microcontrolador.

### Construcción a partir de rotación y traslación

Es literalmente la fórmula $\sigma = r + \varepsilon\,\tfrac{1}{2}\,\mathbf{t}\,r$:

```rust
/// Create a new DualQuaternion from a rotation(Quaternion) and translation(V3)
pub fn new_from_rot_trans(rot: &Quaternion<T>, translation: &V3<T>) -> Self {
    let one = T::one();
    let half = one / (one + one);
    let q_real = rot.normalize().expect("the quaternion it can't be zero!!!");
    let q_dual = (Quaternion::new_imag(translation) * half) * q_real;
    Self {
        q_real,
        q_dual,
        normalized: true,
    }
}
```

También hay constructores para traslaciones puras (`new_from_translation`),
rotaciones puras (`new_from_rotation`, `new_from_rotation_matrix`), puntos
(`new_from_point`) y matrices homogéneas (`new_from_homogeneous`), además del
camino de vuelta con `to_homogeneous`.

### El producto

Gracias a la sobrecarga de operadores, el producto se lee igual que la ecuación
$q_{r_1} q_{r_2} + \varepsilon\,(q_{r_1} q_{d_2} + q_{d_1} q_{r_2})$:

```rust
impl<T: Num + Copy> Mul for DualQuaternion<T> {
    type Output = Self;

    #[inline(always)]
    fn mul(self, rhs: Self) -> Self::Output {
        let q_real = self.q_real * rhs.q_real;
        let q_dual = self.q_real * rhs.q_dual + self.q_dual * rhs.q_real;
        Self::new(q_real, q_dual)
    }
}
```

### Conjugados, traslación e inversa

Los tres conjugados son una línea cada uno:

```rust
pub fn conj(&self) -> Self {
    Self::new(self.q_real.conj(), self.q_dual.conj())
}

pub fn conj_as_dual(&self) -> Self {
    Self::new(self.q_real, -self.q_dual)
}

pub fn conj_combined(&self) -> Self {
    Self::new(self.q_real.conj(), -self.q_dual.conj())
}
```

La traslación sale de $\mathbf{t} = 2\,q_d\,q_r^*$:

```rust
pub fn get_translation(&self) -> V3<T> {
    let one = T::one();
    let two = one + one;
    ((self.dual() * two) * self.real().conj()).imag()
}
```

Y la inversa aprovecha la bandera `normalized`: si es unitario, alcanza con
conjugar; si no, usa la fórmula general
$\sigma^{-1} = q_r^{-1} - \varepsilon\, q_r^{-1}\, q_d\, q_r^{-1}$:

```rust
pub fn inverse(&self) -> Self {
    if self.normalized {
        self.conj()
    } else {
        let q_real_inv = self
            .q_real
            .inverse()
            .expect("the zero Quaternion cannot be inverted");
        Self::new(q_real_inv, -q_real_inv * self.q_dual * q_real_inv)
    }
}
```

### Parámetros de tornillo

Para pasar de un cuaternión dual a $(\mathbf{l}, \mathbf{m}, \theta, d)$ sigo el
apunte *"Dual Quaternions"* de Yan-Bin Jia. Las fórmulas son

$$
\theta = 2\,\operatorname{atan2}(\|\mathbf{q}_r\|, q_{r_0}),\quad
\mathbf{l} = \frac{\mathbf{q}_r}{\sin\frac{\theta}{2}},\quad
d = \mathbf{t}\cdot\mathbf{l},\quad
\mathbf{m} = \frac{1}{2}\Big(\mathbf{t}\times\mathbf{l} + (\mathbf{t} - d\,\mathbf{l})\cot\frac{\theta}{2}\Big)
$$

El caso $\theta = 0$ (traslación pura) hay que tratarlo aparte: el eje es la
dirección de la traslación y la recta está "en el infinito", que en el código
se señaliza con un momento de componentes infinitas:

```rust
pub fn get_screw_parameters(&self) -> (V3<T>, V3<T>, T, T) {
    let one = T::one();
    let two = one + one;
    let half = one / two;
    let theta = self.real().get_angle();
    let t = self.get_translation();

    if !nearly_zero(theta) {
        let l = self.real().imag() / T::sin(theta / two);
        let d = t * l;
        let cot = one / T::tan(theta / two);
        let m = (t.cross(l) + (t - l * d) * cot) * half;
        (l, m, theta, d)
    } else {
        let d = t.norm2();
        let mut l = V3::zero();
        if !nearly_zero(d) {
            l = t / d;
        }
        let inf = T::infinity();
        let m = V3::new_from(inf, inf, inf);
        (l, m, theta, d)
    }
}
```

El camino inverso, `new_from_screw_parameters`, es la expansión de
$\cos\frac{\hat\theta}{2} + \sin\frac{\hat\theta}{2}\,\hat{\mathbf{l}}$ que vimos antes:

```rust
pub fn new_from_screw_parameters(l: &V3<T>, m: &V3<T>, theta: T, d: T) -> Self {
    let one = T::one();
    let two = one + one;
    let (sin, cos) = (theta / two).sin_cos();
    let q_real = Quaternion::new(cos, *l * sin);
    let q_dual = Quaternion::new(sin * (-d / two), *m * sin + *l * (d / two) * cos);
    Self::new(q_real, q_dual)
}
```

### Potencia y ScLERP

`pow` recupera el eje y el ángulo dual, los escala por el exponente y vuelve a
armar el cuaternión dual:

```rust
pub fn pow(&self, exponent: T) -> Self {
    let one = T::one();
    let two = one + one;
    let theta = two * T::acos(self.real().real());
    let (s, c) = (theta / two).sin_cos();
    if nearly_zero(theta) {
        Self::new_from_point(&(self.get_translation() * exponent))
    } else {
        let s0 = self.real().imag() / s;
        let d = self.dual().real() * -two / s;
        let se = (self.dual().imag() - s0 * (d / two) * c) / s;

        let (s_exp, c_exp) = (exponent * theta / two).sin_cos();
        let q_real = Quaternion::new(c_exp, s0 * s_exp);
        let q_dual = Quaternion::new(
            s_exp * -exponent * d / two,
            s0 * c_exp * exponent * d / two + se * s_exp,
        );
        Self::new(q_real, q_dual)
    }
}
```

Y con eso ScLERP queda en una línea, más un detalle importante: $r$ y $-r$
representan la misma rotación, así que si el producto escalar entre las partes
reales es negativo damos vuelta el signo para ir siempre por el camino más corto
(Kavan y Žára, 2005):

```rust
pub fn screw_lerp(begin: &Self, end: &Self, tau: T) -> Self {
    let one = T::one();
    let mut start = *begin;
    if (start.real() * end.real()).real() < T::zero() {
        start.q_real = begin.real() * -one;
    }
    start * (start.inverse() * *end).pow(tau)
}
```

### Probándolo

Armemos una transformación que rota 90° alrededor de $z$ y traslada 10 unidades
en $x$, transformemos un punto e interpolemos desde la identidad:

```rust
use static_math::{DualQuaternion, Quaternion, V3};

fn main() {
    // rotación de 90° alrededor de z seguida de una traslación de 10 en x
    let r = Quaternion::rotation(90f64.to_radians(), &V3::z_axis());
    let sigma = DualQuaternion::new_from_rot_trans(&r, &V3::new_from(10.0, 0.0, 0.0));

    // transformamos el punto (1, 0, 0): p' = σ (1 + εp) σ̄*
    let p = DualQuaternion::new_from_point(&V3::new_from(1.0, 0.0, 0.0));
    let p_prima = (sigma * p * sigma.conj_combined()).dual().imag();
    println!("p' = {:?}", p_prima);

    // parámetros del tornillo
    let (l, m, theta, d) = sigma.get_screw_parameters();
    println!("l = {:?}, m = {:?}, θ = {:.1}°, d = {:.1}", l, m, theta.to_degrees(), d);

    // interpolamos a lo largo del tornillo
    for tau in [0.0, 0.25, 0.5, 0.75, 1.0] {
        let s = DualQuaternion::screw_lerp(&DualQuaternion::one(), &sigma, tau);
        let t = s.get_translation();
        println!(
            "τ = {:.2}  θ = {:5.1}°  t = ({:6.3}, {:6.3}, {:6.3})",
            tau, s.real().get_angle().to_degrees(), t[0], t[1], t[2]
        );
    }
}
```

La salida:

```text
p' = V3([10.0, 1.0, 0.0])
l = V3([0.0, 0.0, 1.0]), m = V3([5.000000000000001, -5.0, 0.0]), θ = 90.0°, d = 0.0
τ = 0.00  θ =   0.0°  t = ( 0.000,  0.000,  0.000)
τ = 0.25  θ =  22.5°  t = ( 2.294, -1.533,  0.000)
τ = 0.50  θ =  45.0°  t = ( 5.000, -2.071,  0.000)
τ = 0.75  θ =  67.5°  t = ( 7.706, -1.533,  0.000)
τ = 1.00  θ =  90.0°  t = (10.000,  0.000,  0.000)
```

Lo interesante está en los parámetros del tornillo: $d = 0$, o sea que
"rotar 90° y trasladar 10 en $x$" es en realidad **una rotación pura** de 90°
alrededor de un eje paralelo a $z$. ¿Por dónde pasa ese eje? El punto de la
recta más cercano al origen es

$$
\mathbf{p} = \mathbf{l}\times\mathbf{m} = (0, 0, 1)\times(5, -5, 0) = (5, 5, 0)
$$

y efectivamente, girar el origen 90° alrededor de $(5, 5)$ lo lleva a
$(10, 0)$. Por eso la traslación interpolada no avanza en línea recta: recorre
un arco de circunferencia de radio $5\sqrt{2}$ centrado en $(5, 5, 0)$ (a mitad
de camino $y = 5 - 5\sqrt{2} \approx -2.071$). Esa es la trayectoria "natural"
que sigue un cuerpo rígido, y es justamente lo que interpolando rotación y
traslación por separado no conseguimos.

> **Ojo con `transform_point`:** el método del crate calcula
> $\sigma\,(1 + \varepsilon\,\mathbf{p})\,\sigma^*$ con el conjugado de
> cuaternión, y con eso la traslación se cancela: para el ejemplo de arriba
> devuelve `(0, 1, 0)`, o sea solo la parte rotada. Sirve para transformar
> **vectores** (direcciones), que es lo que verifica su test. Para transformar
> **puntos** hay que usar el conjugado combinado como en el ejemplo.

## Para seguir leyendo

- El código completo está en
  [`src/dual_quaternion.rs`](https://github.com/elsuizo/static-math/blob/master/src/dual_quaternion.rs)
  y el crate en [crates.io/crates/static-math](https://crates.io/crates/static-math).
- Yan-Bin Jia, *Dual Quaternions*, apuntes del curso Com S 477/577 (Iowa State
  University): la referencia que usé para los parámetros de tornillo.
- L. Kavan y J. Žára, *Spherical Blend Skinning* (2005): el truco del signo en
  la interpolación.
