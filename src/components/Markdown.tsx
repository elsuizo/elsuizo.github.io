import ReactMarkdown, { type Components } from 'react-markdown'
import remarkGfm from 'remark-gfm'
import remarkMath from 'remark-math'
import rehypeKatex from 'rehype-katex'
import rehypeHighlight from 'rehype-highlight'
import type { Element, ElementContent } from 'hast'
import 'katex/dist/katex.min.css'
import { resolveAsset, type Post } from '../posts'
import { toEmbed, type Embed } from '../embed'
import rehypeLowEntropy from '../lowEntropy'

function textOf(node: ElementContent): string {
  if (node.type === 'text') return node.value
  if (node.type === 'element') return node.children.map(textOf).join('')
  return ''
}

/** Un párrafo cuyo único contenido es una URL suelta a un video se convierte en un embed. */
function embedFromParagraph(node: Element | undefined): Embed | null {
  if (!node) return null
  const kids = node.children.filter((c) => !(c.type === 'text' && !c.value.trim()))
  if (kids.length !== 1) return null
  const only = kids[0]
  if (only.type !== 'element' || only.tagName !== 'a') return null
  const href = String(only.properties?.href ?? '')
  if (textOf(only).trim() !== href) return null
  return toEmbed(href)
}

function VideoEmbed({ embed }: { embed: Embed }) {
  return (
    <figure className="embed">
      {embed.kind === 'iframe' ? (
        <iframe
          src={embed.src}
          title={embed.title}
          loading="lazy"
          allow="accelerometer; clipboard-write; encrypted-media; gyroscope; picture-in-picture; web-share"
          referrerPolicy="strict-origin-when-cross-origin"
          allowFullScreen
        />
      ) : (
        <video src={embed.src} controls preload="metadata" />
      )}
    </figure>
  )
}

export default function Markdown({ post }: { post: Post }) {
  const components: Components = {
    p({ node, children }) {
      const embed = embedFromParagraph(node)
      return embed ? <VideoEmbed embed={embed} /> : <p>{children}</p>
    },
    img({ src, alt }) {
      const url = resolveAsset(post, String(src ?? ''))
      const video = toEmbed(url)
      if (video?.kind === 'video') return <video src={url} controls preload="metadata" />
      return <img src={url} alt={alt ?? ''} loading="lazy" />
    },
    a({ href, children }) {
      const external = /^https?:\/\//.test(href ?? '')
      return (
        <a href={href} {...(external ? { target: '_blank', rel: 'noreferrer' } : {})}>
          {children}
        </a>
      )
    },
  }

  return (
    <div className="prose">
      <ReactMarkdown
        remarkPlugins={[remarkGfm, remarkMath]}
        rehypePlugins={[rehypeKatex, [rehypeHighlight, { detect: false }], rehypeLowEntropy]}
        components={components}
      >
        {post.body}
      </ReactMarkdown>
    </div>
  )
}
