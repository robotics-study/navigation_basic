// vite build 뒤에 실행되어 모든 페이지를 두 언어의 정적 HTML로 적는다. 스크립트를 실행하지 않는 크롤러와 링크
// 미리보기도 페이지마다 제목, 설명, 본문을 읽는다. 브라우저에서는 앱이 준비되면 이 본문을 대신한다(Settled).
import {mkdirSync, readFileSync, writeFileSync} from "node:fs"
import {dirname, join} from "node:path"
import {text} from "node:stream/consumers"
import {PassThrough} from "node:stream"
import {fileURLToPath, pathToFileURL} from "node:url"

const root = join(dirname(fileURLToPath(import.meta.url)), "..")
const dist = join(root, "dist")
const {pages} = await import(pathToFileURL(join(root, ".ssr/entry-server.mjs")).href)
const template = readFileSync(join(dist, "index.html"), "utf8")

const escape = (text) => text.replaceAll("&", "&amp;").replaceAll('"', "&quot;").replaceAll("<", "&lt;")
const swap = (html, pattern, put) => {
    if (!pattern.test(html)) throw new Error(`prerender: ${pattern} not found`)
    return html.replace(pattern, put)
}

// 속성이 key와 같은 태그를 찾아 value를 적는다.
const write = (html, [tag, key, value]) => {
    let found = 0
    const next = html.replace(new RegExp(`<${tag}\\b[^>]*>`, "g"), (text) => {
        if (!Object.entries(key).every(([k, v]) => new RegExp(`\\s${k}="${v}"`).test(text))) return text
        if (tag === "link" && !key.hreflang && text.includes("hreflang=")) return text
        found++
        return Object.entries(value).reduce((t, [k, v]) =>
            swap(t, new RegExp(`(\\s${k}=")[^"]*(")`), (_, a, b) => a + escape(v) + b), text)
    })
    if (found !== 1) throw new Error(`prerender: ${found} tags for ${JSON.stringify(key)}`)
    return next
}

// KaTeX는 같은 수식을 MathML과 HTML로 두 번 적는다. 정적 본문에는 글자 배치가 필요 없는 MathML만 남긴다.
const HTML_MATH = '<span class="katex-html"'
const lean = (body) => {
    let [out, at] = ["", 0]
    for (let from = body.indexOf(HTML_MATH); from >= 0; from = body.indexOf(HTML_MATH, at)) {
        out += body.slice(at, from)
        const tags = /<span\b|<\/span>/g
        tags.lastIndex = from
        let depth = 0
        do {
            const tag = tags.exec(body)
            if (!tag) throw new Error("prerender: unclosed formula")
            depth += tag[0] === "</span>" ? -1 : 1
        } while (depth > 0)
        at = tags.lastIndex
    }
    // KaTeX의 CSS는 이 class가 붙은 MathML을 화면에서 숨긴다.
    return (out + body.slice(at)).replace(/<annotation\b.*?<\/annotation>/gs, "").replaceAll(' class="katex-mathml"', "")
}

// lazy로 받는 본문까지 다 온 뒤에 적는다.
const bodyOf = (render) => new Promise((done, fail) => {
    const stream = render({onAllReady: () => done(text(stream.pipe(new PassThrough()))), onError: fail})
})

for (const {title, lang, url, tags, data, render} of pages) {
    let html = swap(template, /<html lang="[^"]*"/, () => `<html lang="${lang}"`)
    html = swap(html, /<title>[^<]*<\/title>/, () => `<title>${escape(title)}</title>`)
    html = tags.reduce(write, html)
    html = swap(html, /(<script id="page-jsonld" type="application\/ld\+json">)[\s\S]*?(<\/script>)/,
        (_, a, b) => a + JSON.stringify(data).replaceAll("<", "\\u003c") + b)
    const body = lean(await bodyOf(render))
    html = swap(html, /<div id="root"(?: class="([^"]*)")?><\/div>/, (_, look = "") =>
        `<div id="root" class="${look} waiting"></div>\n<div id="static" class="${look}">${body}</div>`)
    // 주소는 https://<host>/<repo>/<경로>/ 이고, dist가 <repo>에 놓인다.
    const folder = join(dist, new URL(url).pathname.split("/").slice(2).join("/"))
    mkdirSync(folder, {recursive: true})
    writeFileSync(join(folder, "index.html"), html)
}

// 없는 주소도 앱이 열리게 한다 (GitHub Pages는 404.html을 보낸다).
writeFileSync(join(dist, "404.html"), template)

const alternates = (tags) => tags.filter(([, key]) => key.hreflang)
    .map(([, {hreflang}, {href}]) => `    <xhtml:link rel="alternate" hreflang="${hreflang}" href="${href}"/>\n`).join("")
writeFileSync(join(dist, "sitemap.xml"), `<?xml version="1.0" encoding="UTF-8"?>
<urlset xmlns="http://www.sitemaps.org/schemas/sitemap/0.9" xmlns:xhtml="http://www.w3.org/1999/xhtml">
${pages.map(({url, tags}) => `  <url>\n    <loc>${url}</loc>\n${alternates(tags)}  </url>\n`).join("")}</urlset>
`)
console.log(`prerender: ${pages.length} pages, 404.html and sitemap.xml`)
