/**
 * Los posts viven en content/ como markdown (mismo formato que usaba Zola):
 *   content/<slug>/index.md      -> /<slug>/
 *   content/<slug>/<otro>.md     -> /<slug>/<otro>/
 * Archivos que empiezan con "_" se ignoran.
 */

export interface Post {
  slug: string
  title: string
  date: string
  tags: string[]
  description: string
  body: string
  /** carpeta del post dentro de content/, para resolver imágenes relativas */
  dir: string
}

const sources = import.meta.glob<string>('/content/**/*.md', {
  query: '?raw',
  import: 'default',
  eager: true,
})

const assets = import.meta.glob<string>('/content/**/*.{png,jpg,jpeg,gif,svg,webp,mp4,webm}', {
  query: '?url',
  import: 'default',
  eager: true,
})

type Meta = Record<string, string | string[]>

/** Front matter TOML (+++) o YAML (---) simple: `clave = valor`, `clave: valor`, listas inline. */
function parseFrontMatter(raw: string): { meta: Meta; body: string } {
  const m = raw.match(/^(\+\+\+|---)\r?\n([\s\S]*?)\r?\n\1\r?\n?/)
  if (!m) return { meta: {}, body: raw }
  const meta: Meta = {}
  for (const line of m[2].split(/\r?\n/)) {
    const kv = line.match(/^\s*([A-Za-z_][\w-]*)\s*[=:]\s*(.+?)\s*$/)
    if (!kv) continue
    const [, key, value] = kv
    if (value.startsWith('[')) {
      meta[key] = [...value.matchAll(/["']([^"']+)["']/g)].map((x) => x[1])
    } else {
      meta[key] = value.replace(/^["']|["']$/g, '')
    }
  }
  return { meta, body: raw.slice(m[0].length) }
}

/** Shortcodes heredados de Zola -> markdown que entiende el renderer. */
function expandShortcodes(body: string): string {
  return body
    .replace(
      /\{\{\s*youtube\(\s*id\s*=\s*"([^"]+)"[^)]*\)\s*\}\}/g,
      (_, id: string) => `\n\nhttps://www.youtube.com/watch?v=${id}\n\n`,
    )
    .replace(/\{\{\s*gif\(\s*url\s*=\s*"([^"]+)"[^)]*\)\s*\}\}/g, (_, url: string) => `![](${url})`)
}

function excerpt(body: string, max = 170): string {
  const text = body
    .replace(/```[\s\S]*?```/g, '')
    .replace(/\$\$[\s\S]*?\$\$/g, '')
    .split(/\n\s*\n/)
    .map((p) => p.trim())
    .find((p) => p && !p.startsWith('#') && !p.startsWith('http') && !p.startsWith('!['))
  if (!text) return ''
  const plain = text
    .replace(/!\[[^\]]*\]\([^)]*\)/g, '')
    .replace(/\[([^\]]+)\]\([^)]*\)/g, '$1')
    .replace(/[`*_>]/g, '')
    .replace(/\s+/g, ' ')
    .trim()
  return plain.length > max ? plain.slice(0, max).replace(/\s\S*$/, '') + '…' : plain
}

export const posts: Post[] = Object.entries(sources)
  .filter(([path]) => !path.split('/').pop()!.startsWith('_'))
  .map(([path, raw]) => {
    const rel = path.replace(/^\/content\//, '').replace(/\.md$/, '')
    const slug = rel.endsWith('/index') ? rel.slice(0, -'/index'.length) : rel
    const { meta, body } = parseFrontMatter(raw)
    const tags = Array.isArray(meta.tags) ? meta.tags : []
    const expanded = expandShortcodes(body)
    return {
      slug,
      title: String(meta.title ?? slug),
      date: String(meta.date ?? ''),
      tags,
      description: typeof meta.description === 'string' ? meta.description : excerpt(expanded),
      body: expanded,
      dir: path.slice(0, path.lastIndexOf('/')),
      draft: meta.draft === 'true',
    }
  })
  .filter((p) => !p.draft)
  .sort((a, b) => b.date.localeCompare(a.date))

export const allTags = [...new Set(posts.flatMap((p) => p.tags))].sort()

export const postPath = (p: Post) => `/${p.slug}/`

export function findPost(pathname: string): Post | undefined {
  const slug = decodeURIComponent(pathname).replace(/^\/+|\/+$/g, '')
  return posts.find((p) => p.slug === slug)
}

/** Resuelve `./foto.png` relativo a la carpeta del post a la URL empaquetada por Vite. */
export function resolveAsset(post: Post, src: string): string {
  if (/^([a-z]+:)?\/\//i.test(src) || src.startsWith('/') || src.startsWith('data:')) return src
  const parts = `${post.dir}/${src}`.split('/')
  const stack: string[] = []
  for (const part of parts) {
    if (part === '.' || part === '') continue
    if (part === '..') stack.pop()
    else stack.push(part)
  }
  return assets['/' + stack.join('/')] ?? src
}
