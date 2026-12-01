export type Embed =
  | { kind: 'iframe'; src: string; title: string }
  | { kind: 'video'; src: string }

function seconds(t: string | null): number {
  if (!t) return 0
  if (/^\d+$/.test(t)) return Number(t)
  const m = t.match(/(?:(\d+)h)?(?:(\d+)m)?(?:(\d+)s)?/)
  return m ? Number(m[1] ?? 0) * 3600 + Number(m[2] ?? 0) * 60 + Number(m[3] ?? 0) : 0
}

/** Si la URL es un video embebible (YouTube, Vimeo o un archivo de video), devuelve cómo embeberlo. */
export function toEmbed(href: string): Embed | null {
  let url: URL
  try {
    url = new URL(href, window.location.origin)
  } catch {
    return null
  }
  const host = url.hostname.replace(/^(www|m)\./, '')

  let ytId: string | null = null
  if (host === 'youtu.be') ytId = url.pathname.slice(1)
  else if (host === 'youtube.com' || host === 'youtube-nocookie.com') {
    if (url.pathname === '/watch') ytId = url.searchParams.get('v')
    else ytId = url.pathname.match(/^\/(?:embed|shorts|live)\/([^/?]+)/)?.[1] ?? null
  }
  if (ytId && /^[\w-]{6,}$/.test(ytId)) {
    const start = seconds(url.searchParams.get('t') ?? url.searchParams.get('start'))
    return {
      kind: 'iframe',
      title: 'Video de YouTube',
      src: `https://www.youtube-nocookie.com/embed/${ytId}${start ? `?start=${start}` : ''}`,
    }
  }

  const vimeo = host === 'vimeo.com' ? url.pathname.match(/^\/(\d+)/)?.[1] : null
  if (vimeo) return { kind: 'iframe', title: 'Video de Vimeo', src: `https://player.vimeo.com/video/${vimeo}` }

  if (/\.(mp4|webm|ogv)$/i.test(url.pathname)) return { kind: 'video', src: href }
  return null
}
