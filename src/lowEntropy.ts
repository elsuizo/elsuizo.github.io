/**
 * Ajustes finos sobre el resaltado de highlight.js para imitar el colorscheme
 * low_entropy de Neovim (github.com/elsuizo/Dots_files, Vim/nvim/colors/low_entropy.lua).
 *
 * highlight.js no distingue algunas cosas que el colorscheme sí pinta distinto
 * (por ejemplo `mut`, `self`, `?`, `panic!` vs `assert!`, o `Some` vs `true`),
 * así que se reclasifican esos tokens agregando clases `le-*` que define
 * code-theme.css. Va después de rehype-highlight.
 */
import type { Element, ElementContent, Root } from 'hast'

const textOf = (node: ElementContent): string =>
  node.type === 'text' ? node.value : node.type === 'element' ? node.children.map(textOf).join('') : ''

const classes = (el: Element): string[] => {
  const c: unknown = el.properties?.className
  return Array.isArray(c) ? c.map(String) : typeof c === 'string' ? c.split(' ') : []
}

const addClass = (el: Element, name: string) => {
  el.properties = { ...el.properties, className: [...classes(el), name] }
}

const PANIC = new Set(['panic!', 'unimplemented!', 'unreachable!', 'todo!'])
const VARIANTS = new Set(['Some', 'None', 'Ok', 'Err'])

/** Clase extra para un token de highlight.js, según su tipo y su texto. */
function classify(el: Element): string | null {
  const c = classes(el)
  const text = textOf(el).trim() // `let mut x` trae "mut " con el espacio
  const is = (name: string) => c.includes(`hljs-${name}`)

  if ((is('built_in') || is('keyword')) && text.endsWith('!')) {
    if (PANIC.has(text)) return 'le-panic' // rustPanic
    if (text.includes('assert')) return 'le-assert' // rustAssert
    return 'le-macro' // Macro
  }
  if (is('keyword') && text === 'mut') return 'le-mut' // rustMutable
  if (is('keyword') && text === 'self') return 'le-self' // rustSelf
  // `Some(x)` highlight.js lo toma como llamada a función
  if ((is('literal') || is('title')) && VARIANTS.has(text)) return 'le-constant' // Constant
  if (is('built_in')) return 'le-type' // rustTrait -> rustType
  return null
}

/** Envuelve cada `?` del código "suelto" (fuera de strings y comentarios). */
function wrapQuestionMarks(code: Element) {
  code.children = code.children.flatMap((child): ElementContent[] => {
    if (child.type !== 'text' || !child.value.includes('?')) return [child]
    return child.value
      .split(/(\?)/)
      .filter(Boolean)
      .map((part) =>
        part === '?'
          ? { type: 'element', tagName: 'span', properties: { className: ['le-question'] }, children: [{ type: 'text', value: '?' }] }
          : { type: 'text', value: part },
      )
  })
}

function walk(node: Root | Element, inCode: boolean) {
  for (const child of node.children) {
    if (child.type !== 'element') continue
    const isCode = child.tagName === 'code' && classes(child).includes('hljs')
    if (inCode && child.tagName === 'span') {
      const extra = classify(child)
      if (extra) addClass(child, extra)
    }
    if (isCode && classes(child).includes('language-rust')) wrapQuestionMarks(child)
    walk(child, inCode || isCode)
  }
}

export default function rehypeLowEntropy() {
  return (tree: Root) => walk(tree, false)
}
