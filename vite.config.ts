import { defineConfig, type Plugin } from 'vite'
import react from '@vitejs/plugin-react'
import { copyFileSync, mkdirSync, readdirSync, statSync, writeFileSync } from 'node:fs'
import { join, relative } from 'node:path'

const CONTENT = 'content'

/** Todas las rutas de posts: content/foo/index.md -> foo, content/foo/bar.md -> foo/bar */
function postRoutes(dir = CONTENT): string[] {
  return readdirSync(dir).flatMap((name) => {
    const full = join(dir, name)
    if (statSync(full).isDirectory()) return postRoutes(full)
    if (!name.endsWith('.md') || name.startsWith('_')) return []
    const rel = relative(CONTENT, full).replace(/\.md$/, '')
    return [rel.endsWith('/index') ? rel.slice(0, -'/index'.length) : rel]
  })
}

/**
 * GitHub Pages no sabe de rutas de React: copiamos index.html a cada URL de post
 * (así /ros-rust/ responde 200 y conserva los links viejos) y a 404.html para el
 * resto (ej. /tags/rust/). Las imágenes de los posts las empaqueta Vite.
 */
function githubPages(): Plugin {
  return {
    name: 'github-pages-routes',
    apply: 'build',
    closeBundle() {
      const out = 'dist'
      const html = join(out, 'index.html')
      for (const route of postRoutes()) {
        mkdirSync(join(out, route), { recursive: true })
        copyFileSync(html, join(out, route, 'index.html'))
      }
      copyFileSync(html, join(out, '404.html'))
      // sin Jekyll: GitHub Pages sirve los archivos tal cual
      writeFileSync(join(out, '.nojekyll'), '')
    },
  }
}

export default defineConfig({
  plugins: [react(), githubPages()],
  // sitio de usuario (elsuizo.github.io) -> se sirve desde la raíz
  base: '/',
  build: { chunkSizeWarningLimit: 700 },
})
