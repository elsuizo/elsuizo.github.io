# elsuizo.github.io

Blog personal, hecho en React + TypeScript (Vite) con estética cyberpunk.

```bash
npm install
npm run dev      # http://localhost:5173
npm run build    # genera dist/
```

Cada push a `main` compila el sitio y publica `dist/` en la rama `gh-pages`
(ver `.github/workflows/deploy.yml`).

## Escribir un post

Crear `content/<slug>/index.md` (queda en `/<slug>/`). Las imágenes van en la
misma carpeta y se referencian relativas: `![](./foto.png)`.

```md
+++
title = "Título del post"
date = 2026-12-01
tags = ["Rust", "ROS"]
# description = "opcional, si no se usa el primer párrafo"
# draft = true
+++

Texto con **markdown**, tablas y listas (GFM).
```

### Ecuaciones (LaTeX, con KaTeX)

```md
En línea: $e^{i\pi} + 1 = 0$

En bloque:

$$
\dot{x} = A x + B u
$$
```

### Videos

Pegar la URL sola en su propio párrafo y se embebe:

```md
https://www.youtube.com/watch?v=2Cmdu6mkxD0
https://youtu.be/2Cmdu6mkxD0?t=30      (arranca en el segundo 30)
https://vimeo.com/76979871
./mi-video.mp4                          (archivo en la carpeta del post)
```

Un link con texto (`[mirá esto](https://youtu.be/...)`) queda como link normal.
También sigue funcionando el shortcode viejo de Zola `{{ youtube(id="...") }}`.
