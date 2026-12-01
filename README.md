# elsuizo.github.io

Blog personal hecho con React + Vite.

```bash
npm install
npm run dev     # http://localhost:5173
npm run build   # genera dist/
```

## Escribir un post

Crear `src/content/<slug>/index.md` (queda publicado en `/<slug>/`):

```markdown
+++
title = "Titulo del post"
date = 2026-12-01
[taxonomies]
tags = ["Rust", "ROS"]
+++

Texto con LaTeX inline $\dot{x} = v\cos\theta$ y en bloque:

$$
\mathbf{T} = \begin{bmatrix} R & t \\ 0 & 1 \end{bmatrix}
$$

Un video de YouTube es un link solo en su linea:

https://www.youtube.com/watch?v=2Cmdu6mkxD0

(tambien sirve `{{ youtube(id="2Cmdu6mkxD0") }}` y `https://youtu.be/ID?t=42`)

Imagenes al lado del post: ![](./foto.png)

Animacion del robot detectando obstaculos: {{ robot() }}
```

Para agregar proyectos a la home, editar la lista `projects` en `src/pages/Home.tsx`.

Al hacer push a `main`, GitHub Actions construye el sitio y lo publica en la rama `gh-pages`.
