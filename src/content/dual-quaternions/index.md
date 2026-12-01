+++
title = "Dual Quaternions en Rust"
date = 2026-12-01
[taxonomies]
categories = ["article"]
tags = ["Rust", "Matemática", "Robótica"]
+++

# Dual Quaternions

En robótica y en gráficos necesitamos todo el tiempo describir **transformaciones
rígidas**: una rotación más una traslación. La herramienta clásica es la matriz
homogénea de $4 \times 4$, pero hay una alternativa más compacta y con
propiedades muy lindas: los **cuaterniones duales** (*dual quaternions*).

Con solo 8 números representan cualquier elemento de $SE(3)$, se componen con un
producto, se invierten con un conjugado y permiten interpolar entre dos poses
siguiendo un movimiento de tornillo con velocidad constante (*ScLERP*).

En este post primero hago un resumen de la matemática y después muestro cómo lo
implementé en Rust en mi crate
[`static-math`](https://github.com/elsuizo/static-math).

## Números duales

Un número dual se parece a un número complejo, pero en lugar de la unidad
imaginaria $i$ con $i^2 = -1$ usamos una unidad $\varepsilon$ que es
**nilpotente**:

$$
\hat{a} = a + \varepsilon\, b, \qquad \varepsilon^2 = 0, \quad \varepsilon \neq 0
$$

donde $a$ es la parte real y $b$ la parte dual. La suma y el producto salen de
aplicar la distributiva y tirar todo lo que tenga $\varepsilon^2$:

$$
\begin{aligned}
\hat{a}_1 + \hat{a}_2 &= (a_1 + a_2) + \varepsilon\,(b_1 + b_2) \\
\hat{a}_1\, \hat{a}_2 &= a_1 a_2 + \varepsilon\,(a_1 b_2 + b_1 a_2)
\end{aligned}
$$

Una consecuencia muy útil es que la serie de Taylor se corta en el primer
término, entonces para cualquier función suave:

$$
f(a + \varepsilon\, b) = f(a) + \varepsilon\, b\, f'(a)
$$

Así, por ejemplo:

$$
\sin(\theta + \varepsilon\, d) = \sin\theta + \varepsilon\, d\cos\theta, \qquad
\cos(\theta + \varepsilon\, d) = \cos\theta - \varepsilon\, d\sin\theta
$$

Vamos a usar esto más adelante con los ángulos duales.

## Repaso de cuaterniones

Un cuaternión es

$$
q = q_0 + q_1\, i + q_2\, j + q_3\, k, \qquad i^2 = j^2 = k^2 = ijk = -1
$$

y es muy cómodo escribirlo como un par escalar-vector $q = (s, \mathbf{v})$ con
$s = q_0$ y $\mathbf{v} = (q_1, q_2, q_3)$. Con esa notación el producto (que
**no** es conmutativo) queda:

$$
q_1\, q_2 = \left(s_1 s_2 - \mathbf{v}_1 \cdot \mathbf{v}_2,\;\;
s_1 \mathbf{v}_2 + s_2 \mathbf{v}_1 + \mathbf{v}_1 \times \mathbf{v}_2\right)
$$

El conjugado, la norma y la inversa son:

$$
q^* = (s, -\mathbf{v}), \qquad
\lVert q \rVert^2 = q\, q^* = s^2 + \lVert \mathbf{v} \rVert^2, \qquad
q^{-1} = \frac{q^*}{\lVert q \rVert^2}
$$

Un cuaternión unitario ($\lVert q \rVert = 1$) representa una rotación de un
ángulo $\theta$ alrededor de un eje unitario $\mathbf{n}$:

$$
q = \left(\cos\frac{\theta}{2},\; \sin\frac{\theta}{2}\, \mathbf{n}\right)
$$

y para rotar un vector $\mathbf{p}$ lo escribimos como cuaternión puro
$(0, \mathbf{p})$ y hacemos el "sándwich":

$$
\mathbf{p}' = q\, \mathbf{p}\, q^*
$$

## Cuaterniones duales

Un cuaternión dual es un número dual cuyas partes real y dual son cuaterniones:

$$
\hat{q} = q_r + \varepsilon\, q_d
$$

En total son 8 números reales. Las operaciones salen igual que con los números
duales, teniendo cuidado de respetar el orden en los productos de cuaterniones:

$$
\begin{aligned}
\hat{q}_1 + \hat{q}_2 &= (q_{r1} + q_{r2}) + \varepsilon\,(q_{d1} + q_{d2}) \\
\hat{q}_1\, \hat{q}_2 &= q_{r1}\, q_{r2} + \varepsilon\,(q_{r1}\, q_{d2} + q_{d1}\, q_{r2}) \\
\lambda\, \hat{q} &= \lambda\, q_r + \varepsilon\, \lambda\, q_d
\end{aligned}
$$

### Tres conjugados

Como tenemos dos estructuras (número dual y cuaternión) hay tres conjugados
posibles:

$$
\begin{aligned}
\hat{q}^* &= q_r^* + \varepsilon\, q_d^* && \text{(conjugado de cuaternión)} \\
\bar{\hat{q}} &= q_r - \varepsilon\, q_d && \text{(conjugado dual)} \\
\hat{q}^{\dagger} = \bar{\hat{q}}^* &= q_r^* - \varepsilon\, q_d^* && \text{(conjugado combinado)}
\end{aligned}
$$

y, al igual que con los cuaterniones, el conjugado invierte el orden de un
producto: $(\hat{q}_1 \hat{q}_2)^* = \hat{q}_2^*\, \hat{q}_1^*$.

### Norma, unitarios e inversa

La norma de un cuaternión dual es un **número dual**:

$$
\hat{q}\, \hat{q}^* = \lVert q_r \rVert^2 + \varepsilon\, 2\,(q_r \cdot q_d)
$$

donde $q_r \cdot q_d$ es el producto escalar de los dos cuaterniones vistos como
vectores de $\mathbb{R}^4$. Decimos que $\hat{q}$ es **unitario** cuando
$\hat{q}\,\hat{q}^* = 1$, es decir:

$$
\lVert q_r \rVert = 1 \qquad \text{y} \qquad q_r \cdot q_d = 0
$$

Para normalizar alcanza con dividir ambas partes por $\lVert q_r \rVert$.

La inversa existe siempre que $q_r \neq 0$:

$$
\hat{q}^{-1} = q_r^{-1} - \varepsilon\, q_r^{-1}\, q_d\, q_r^{-1}
$$

y para un cuaternión dual unitario se reduce a un simple conjugado:

$$
\hat{q}^{-1} = \hat{q}^* \qquad \text{si } \lVert \hat{q} \rVert = 1
$$

## Transformaciones rígidas

Una transformación rígida que primero rota con el cuaternión unitario $q_r$ y
después traslada por $\mathbf{t}$ se representa con el cuaternión dual unitario:

$$
\hat{q} = q_r + \varepsilon\, \frac{1}{2}\, \mathbf{t}\, q_r
$$

donde $\mathbf{t}$ se escribe como cuaternión puro $(0, \mathbf{t})$. Los casos
particulares son:

$$
\hat{q}_{\text{rot}} = q_r + \varepsilon\, 0, \qquad
\hat{q}_{\text{tras}} = 1 + \varepsilon\, \frac{1}{2}\, \mathbf{t}
$$

y la transformación completa es justamente la composición de ambos:

$$
\hat{q} = \hat{q}_{\text{tras}}\; \hat{q}_{\text{rot}}
= \left(1 + \varepsilon\, \tfrac{1}{2}\mathbf{t}\right) q_r
= q_r + \varepsilon\, \tfrac{1}{2}\, \mathbf{t}\, q_r
$$

Para recuperar la traslación despejamos $\mathbf{t}$ usando que $q_r$ es
unitario:

$$
\mathbf{t} = 2\, q_d\, q_r^*
$$

### Transformar un punto

Un punto $\mathbf{p}$ se representa como $\hat{p} = 1 + \varepsilon\, \mathbf{p}$
y se transforma con el sándwich usando el **conjugado combinado**:

$$
\hat{p}' = \hat{q}\; \hat{p}\; \hat{q}^{\dagger}
$$

Si desarrollamos el producto (con $\hat{q}^{\dagger} = q_r^* - \varepsilon\, q_d^*$)
queda:

$$
\hat{p}' = 1 + \varepsilon\left(q_r\, \mathbf{p}\, q_r^* + q_d\, q_r^* - q_r\, q_d^*\right)
= 1 + \varepsilon\left(q_r\, \mathbf{p}\, q_r^* + \mathbf{t}\right)
$$

que es exactamente $\mathbf{p}' = R\,\mathbf{p} + \mathbf{t}$. Ojo: si usáramos
el conjugado de cuaternión $\hat{q}^*$ en lugar de $\hat{q}^{\dagger}$, aparecería
$q_d\, q_r^* + q_r\, q_d^* = \tfrac{1}{2}\mathbf{t} - \tfrac{1}{2}\mathbf{t} = 0$ y la
traslación desaparece: solo quedaría la rotación.

### Composición

Igual que con las matrices homogéneas, componer transformaciones es multiplicar:

$$
\hat{q}_{AC} = \hat{q}_{AB}\; \hat{q}_{BC}
\qquad \Longleftrightarrow \qquad
T_{AC} = T_{AB}\, T_{BC}
$$

donde la matriz homogénea equivalente es:

$$
T =
\begin{bmatrix}
R(q_r) & \mathbf{t} \\
\mathbf{0}^{T} & 1
\end{bmatrix}
\in SE(3)
$$

La ventaja es que el cuaternión dual usa 8 números en lugar de 12 (o 16), la
renormalización es trivial y no hay que re-ortogonalizar matrices de rotación.

## Movimientos de tornillo

El **teorema de Chasles** dice que cualquier movimiento rígido se puede
describir como un *tornillo*: una rotación de ángulo $\theta$ alrededor de un
eje, combinada con una traslación $d$ **a lo largo de ese mismo eje**.

El eje se describe con coordenadas de Plücker $(\mathbf{l}, \mathbf{m})$: una
dirección unitaria $\mathbf{l}$ y un momento $\mathbf{m} = \mathbf{c} \times \mathbf{l}$,
donde $\mathbf{c}$ es cualquier punto del eje (y entonces
$\mathbf{l} \cdot \mathbf{m} = 0$).

Si definimos el **ángulo dual** y el **eje dual**

$$
\hat{\theta} = \theta + \varepsilon\, d, \qquad
\hat{\mathbf{l}} = \mathbf{l} + \varepsilon\, \mathbf{m}
$$

el cuaternión dual tiene exactamente la misma forma que un cuaternión de rotación:

$$
\hat{q} = \cos\frac{\hat{\theta}}{2} + \hat{\mathbf{l}}\, \sin\frac{\hat{\theta}}{2}
$$

Usando la expansión de Taylor de los números duales y separando partes nos
queda:

$$
\begin{aligned}
q_r &= \left(\cos\frac{\theta}{2},\;\; \sin\frac{\theta}{2}\, \mathbf{l}\right) \\[4pt]
q_d &= \left(-\frac{d}{2}\sin\frac{\theta}{2},\;\;
\sin\frac{\theta}{2}\, \mathbf{m} + \frac{d}{2}\cos\frac{\theta}{2}\, \mathbf{l}\right)
\end{aligned}
$$

Y al revés: dado $\hat{q}$ unitario con traslación $\mathbf{t}$, si
$\theta \neq 0$:

$$
\begin{aligned}
\theta &= 2 \arccos(q_{r0}) \\
\mathbf{l} &= \frac{\operatorname{vec}(q_r)}{\sin(\theta/2)} \\
d &= \mathbf{t} \cdot \mathbf{l} \\
\mathbf{m} &= \frac{1}{2}\left(\mathbf{t} \times \mathbf{l}
+ \left(\mathbf{t} - d\, \mathbf{l}\right) \cot\frac{\theta}{2}\right)
\end{aligned}
$$

Si $\theta = 0$ la transformación es una traslación pura: el eje es
$\mathbf{l} = \mathbf{t} / \lVert \mathbf{t} \rVert$, $d = \lVert \mathbf{t} \rVert$
y el eje está "en el infinito", así que $\mathbf{m}$ no está definido.

### Potencia

La forma de tornillo hace que elevar un cuaternión dual a una potencia real sea
muy natural: se escala el ángulo dual y se mantiene el eje.

$$
\hat{q}^{\,\tau} = \cos\frac{\tau\,\hat{\theta}}{2} + \hat{\mathbf{l}}\, \sin\frac{\tau\,\hat{\theta}}{2}
$$

Es decir, $\hat{q}^{\,\tau}$ rota $\tau\,\theta$ y avanza $\tau\, d$ sobre el
mismo eje.

### Interpolación: ScLERP

La *Screw Linear Interpolation* es la extensión de SLERP a cuaterniones duales.
Para ir de $\hat{q}_0$ a $\hat{q}_1$ con $\tau \in [0, 1]$:

$$
\operatorname{ScLERP}(\hat{q}_0, \hat{q}_1; \tau) = \hat{q}_0 \left(\hat{q}_0^{-1}\, \hat{q}_1\right)^{\tau}
$$

El término $\hat{q}_0^{-1}\hat{q}_1$ es la transformación relativa entre las dos
poses, y la potencia la recorre como un tornillo con velocidad de rotación y de
traslación constantes. Como $\hat{q}$ y $-\hat{q}$ representan la misma
transformación, si $q_{r0} \cdot q_{r1} < 0$ se cambia el signo de uno de ellos
para tomar el camino más corto.

## La implementación en Rust

En `static-math` el tipo guarda las dos partes como `Quaternion<T>` y un flag
que recuerda si ya está normalizado (así la inversa puede ser un conjugado):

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

### El producto

Es la fórmula $\hat{q}_1\hat{q}_2 = q_{r1}q_{r2} + \varepsilon(q_{r1}q_{d2} + q_{d1}q_{r2})$
implementando el trait `Mul`, así podemos escribir `dq1 * dq2`:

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

### Conjugados

Los tres conjugados, uno por cada definición:

```rust
impl<T: Num + Copy + Signed> DualQuaternion<T> {
    /// q_r* + ε q_d*
    pub fn conj(&self) -> Self {
        Self::new(self.q_real.conj(), self.q_dual.conj())
    }

    /// q_r - ε q_d
    pub fn conj_as_dual(&self) -> Self {
        Self::new(self.q_real, -self.q_dual)
    }

    /// q_r* - ε q_d*
    pub fn conj_combined(&self) -> Self {
        Self::new(self.q_real.conj(), -self.q_dual.conj())
    }
}
```

### Desde una rotación y una traslación

Directo de $\hat{q} = q_r + \varepsilon\,\tfrac{1}{2}\,\mathbf{t}\,q_r$. Como el
resultado es unitario se marca como normalizado:

```rust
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

y la traslación se recupera con $\mathbf{t} = 2\, q_d\, q_r^*$:

```rust
pub fn get_translation(&self) -> V3<T> {
    let one = T::one();
    let two = one + one;
    ((self.dual() * two) * self.real().conj()).imag()
}
```

### Inversa

Si está normalizado es el conjugado; si no, se usa
$\hat{q}^{-1} = q_r^{-1} - \varepsilon\, q_r^{-1} q_d\, q_r^{-1}$:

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

### Parámetros del tornillo

Las fórmulas de $\theta$, $\mathbf{l}$, $d$ y $\mathbf{m}$ (siguiendo el apunte
*Dual Quaternions* de Yan-Bin Jia). Para la traslación pura se devuelve un
momento infinito, que indica que el eje está en el infinito:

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

y el camino inverso, que es la forma expandida de
$\cos\frac{\hat\theta}{2} + \hat{\mathbf{l}}\sin\frac{\hat\theta}{2}$:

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

`pow` extrae los parámetros del tornillo, escala $\theta$ y $d$ por el
exponente y reconstruye; con eso ScLERP es una línea:

```rust
pub fn screw_lerp(begin: &Self, end: &Self, tau: T) -> Self {
    let one = T::one();
    let mut start = *begin;
    // camino mas corto (Kavan y Zara 2005)
    if (start.real() * end.real()).real() < T::zero() {
        start.q_real = begin.real() * -one;
    }
    start * (start.inverse() * *end).pow(tau)
}
```

## Un ejemplo completo

Tomemos una rotación de $90°$ alrededor de $z$ seguida de una traslación
$\mathbf{t} = (1, 2, 0)$. A mano:

$$
q_r = \left(\tfrac{\sqrt{2}}{2},\; 0,\; 0,\; \tfrac{\sqrt{2}}{2}\right), \qquad
q_d = \tfrac{1}{2}\,\mathbf{t}\, q_r = \left(0,\; \tfrac{3\sqrt{2}}{4},\; \tfrac{\sqrt{2}}{4},\; 0\right)
\approx (0,\; 1.06,\; 0.35,\; 0)
$$

El punto $\mathbf{p} = (1, 0, 0)$ rota a $(0, 1, 0)$ y se traslada a $(1, 3, 0)$.
El eje del tornillo es paralelo a $z$ y pasa por el punto fijo $\mathbf{c}$ que
cumple $R\,\mathbf{c} + \mathbf{t} = \mathbf{c}$, o sea
$\mathbf{c} = (-0.5,\; 1.5,\; 0)$, entonces
$\mathbf{m} = \mathbf{c} \times \mathbf{l} = (1.5,\; 0.5,\; 0)$ y $d = 0$
(la traslación es perpendicular al eje).

Veamos si el código está de acuerdo:

```rust
use static_math::{DualQuaternion, Quaternion, V3};

fn main() {
    // rotacion de 90 grados alrededor de z seguida de una traslacion (1, 2, 0)
    let q = Quaternion::rotation(90f64.to_radians(), &V3::z_axis());
    let t = V3::new_from(1.0, 2.0, 0.0);
    let dq = DualQuaternion::new_from_rot_trans(&q, &t);

    // es lo mismo que componer una traslacion pura con una rotacion pura
    let compuesto =
        DualQuaternion::new_from_translation(&t) * DualQuaternion::new_from_rotation(&q);
    println!("dq        = {}", dq);
    println!("compuesto = {}", compuesto);

    // recuperar la traslacion y la matriz homogenea
    println!("t = {}", dq.get_translation());
    println!("T =\n{}", dq.to_homogeneous());

    // transformar un punto: p' = dq * p * conj_combinado(dq)
    let p = DualQuaternion::new_from_point(&V3::new_from(1.0, 0.0, 0.0));
    let p_prima = (dq * p * dq.conj_combined()).dual().imag();
    println!("p' = {}", p_prima);

    // parametros del tornillo
    let (l, m, theta, d) = dq.get_screw_parameters();
    println!("l = {}m = {}theta = {:.1} grados, d = {:.1}", l, m, theta.to_degrees(), d);

    // ScLERP entre la identidad y dq
    for tau in [0.0, 0.5, 1.0] {
        let dq_tau = DualQuaternion::screw_lerp(&DualQuaternion::one(), &dq, tau);
        println!("tau = {:.1} -> t = {}", tau, dq_tau.get_translation());
    }
}
```

La salida:

```text
dq        = real: q0: 0.71, q:[0.00 0.00 0.71]
dual: q0: 0.00, q:[1.06 0.35 0.00]

compuesto = real: q0: 0.71, q:[0.00 0.00 0.71]
dual: q0: 0.00, q:[1.06 0.35 0.00]

t = [1.00 2.00 0.00]

T =
|0.00     -1.00   0.00      1.00|
|1.00     0.00    0.00      2.00|
|0.00     0.00    1.00      0.00|
|0.00     0.00    0.00      1.00|

p' = [1.00 3.00 0.00]

l = [0.00 0.00 1.00]
m = [1.50 0.50 0.00]
theta = 90.0 grados, d = 0.0

tau = 0.0 -> t = [0.00 0.00 0.00]
tau = 0.5 -> t = [0.91 0.79 0.00]
tau = 1.0 -> t = [1.00 2.00 0.00]
```

Todo coincide con las cuentas a mano. Lo interesante está en $\tau = 0.5$: la
traslación intermedia **no** es el punto medio $(0.5, 1, 0)$ de una
interpolación lineal. Es el resultado de girar $45°$ alrededor del eje del
tornillo que pasa por $(-0.5, 1.5, 0)$, es decir, la pose sigue un arco con
velocidad angular y lineal constantes. Eso es exactamente lo que queremos para
mover un robot o animar un cuerpo rígido de forma suave.

## Referencias

- Yan-Bin Jia, *Dual Quaternions*, apuntes del curso Com S 477/577, Iowa State University.
- L. Kavan, J. Žára, *Spherical Blend Skinning: A Real-time Deformation of Articulated Models*, I3D 2005.
- El código completo está en [`static-math/src/dual_quaternion.rs`](https://github.com/elsuizo/static-math/blob/master/src/dual_quaternion.rs).
