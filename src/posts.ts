import { parse } from 'smol-toml'

// Los posts viven en src/content/<slug>/index.md (y paginas extra como <slug>/otra.md),
// con front matter TOML entre `+++`, igual que en la version Zola del sitio.
const sources = import.meta.glob<string>('/src/content/**/*.md', {
  query: '?raw',
  import: 'default',
  eager: true,
})

// Imagenes que acompanan a cada post, para resolver rutas relativas como ./foto.png
const assets = import.meta.glob<string>('/src/content/**/*.{png,jpg,jpeg,gif,svg,webp}', {
  query: '?url',
  import: 'default',
  eager: true,
})

export type Post = {
  slug: string // ruta publica, ej. "ros-rust" o "rust-principiante/tutorial1"
  dir: string // carpeta del post dentro de src/content
  title: string
  date: string
  tags: string[]
  body: string
  minutes: number
}

function parseFile(path: string, raw: string): Post {
  const match = raw.match(/^\+\+\+\s*\n([\s\S]*?)\n\+\+\+\s*\n?/)
  const meta = (match ? parse(match[1]) : {}) as {
    title?: string
    date?: unknown
    taxonomies?: { tags?: string[] }
  }
  const rel = path.replace('/src/content/', '').replace(/\.md$/, '')
  const dir = rel.split('/').slice(0, -1).join('/')
  const slug = rel.endsWith('/index') ? dir : rel
  const body = expandShortcodes(match ? raw.slice(match[0].length) : raw)
  const words = body.split(/\s+/).length
  return {
    slug,
    dir,
    title: meta.title ?? slug,
    // smol-toml devuelve las fechas TOML como objetos Date
    date: (meta.date instanceof Date ? meta.date.toISOString() : String(meta.date ?? '')).slice(0, 10),
    tags: meta.taxonomies?.tags ?? [],
    body,
    minutes: Math.max(1, Math.round(words / 220)),
  }
}

function youtube(id: string, start?: string): string {
  const query = start ? `?start=${start}` : ''
  return `<div class="video"><iframe src="https://www.youtube-nocookie.com/embed/${id}${query}" title="Video de YouTube" loading="lazy" allow="accelerometer; encrypted-media; gyroscope; picture-in-picture; fullscreen" allowfullscreen></iframe></div>`
}

// Embebe videos y traduce los shortcodes de Zola que usan los posts viejos:
//   {{ youtube(id="2Cmdu6mkxD0") }}            (shortcode de Zola)
//   https://www.youtube.com/watch?v=2Cmdu6mkxD0  (link solo en su linea)
//   https://youtu.be/2Cmdu6mkxD0?t=42            (link corto, con segundo de inicio)
function expandShortcodes(md: string): string {
  return md
    .replace(/\{\{\s*youtube\(id="([\w-]+)"[^)]*\)\s*\}\}/g, (_, id) => youtube(id))
    .replace(
      /^[ \t]*<?https?:\/\/(?:www\.|m\.)?(?:youtube\.com\/(?:watch\?v=|shorts\/|embed\/)|youtu\.be\/)([\w-]{11})(?:[^\s>]*?[?&]t=(\d+)s?)?[^\s>]*>?[ \t]*$/gm,
      (_, id, start) => youtube(id, start),
    )
    .replace(/\{\{\s*gif\(url="([^"]+)"\)\s*\}\}/g, (_, url) => `![](${url})`)
    // {{ robot() }}: animacion del robot detectando obstaculos (ver PostPage)
    .replace(/\{\{\s*robot\(\)\s*\}\}/g, '<div data-robot="true"></div>')
}

export const posts: Post[] = Object.entries(sources)
  .map(([path, raw]) => parseFile(path, raw))
  .sort((a, b) => b.date.localeCompare(a.date) || a.slug.localeCompare(b.slug))

export function findPost(slug: string): Post | undefined {
  return posts.find((p) => p.slug === slug.replace(/^\/+|\/+$/g, ''))
}

export function resolveAsset(post: Post, src: string): string {
  if (/^(https?:)?\/\//.test(src) || src.startsWith('/')) return src
  const clean = src.replace(/^\.\//, '')
  return assets[`/src/content/${post.dir}/${clean}`] ?? src
}

export function formatDate(iso: string): string {
  const d = new Date(`${iso}T12:00:00`)
  return d.toLocaleDateString('es-AR', { day: 'numeric', month: 'long', year: 'numeric' })
}
