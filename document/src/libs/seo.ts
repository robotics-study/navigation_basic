// 페이지의 제목, 설명, Open Graph, canonical, hreflang, JSON-LD. index.html에 심어 둔 태그의 값을 바꾼다.
// 설명문은 마케팅 문구가 아니라 학습 내용(주제·개념) 중심으로 쓴다.

import {Lang, pick} from "./i18n";
import {IAlgoData} from "../../types/global";
import {ALGO_BLURBS, CATEGORIES, SECTIONS} from "../pages/algorithms/roadmap";
import {ISectionIntro} from "../pages/sections";
import {ICategoryIntro} from "../pages/categories";

const ORIGIN = "https://robotics-study.github.io";
const BASE_PATH = "/navigation_basic/";

const SITE: Record<Lang, string> = {
    en: "Navigation · Study",
    ko: "Navigation · Study",
}

const set = (tag: string, key: Attributes, value: Attributes) => {
    const selector = tag + Object.entries(key).map(([k, v]) => `[${k}="${v}"]`).join("")
    let el = document.head.querySelector(selector)
    if (!el) {
        el = document.createElement(tag)
        for (const [k, v] of Object.entries(key)) el.setAttribute(k, v)
        document.head.appendChild(el)
    }
    for (const [k, v] of Object.entries(value)) el.setAttribute(k, v)
}

const LONGEST = 160         // 검색 결과가 보통 보여 주는 설명의 길이

// 앞에서부터 정한 길이에 들어가는 문장까지만 둔다. 문장은 중간에서 자르지 않는다.
function opening(text: string): string {
    const sentences = text.split(/(?<=\.)\s+(?=[A-Z가-힣])/)
    let n = sentences.length
    while (n > 1 && sentences.slice(0, n).join(" ").length > LONGEST) n--
    return sentences.slice(0, n).join(" ")
}

// 소개 뒤에, 정한 길이를 넘지 않을 만큼만 절 제목을 붙인다.
function describe(lang: Lang, text: string, topics: string[]): string {
    const intro = opening(text)
    const label = lang === "ko" ? "주요 내용: " : "Topics: "
    const join = (n: number) => `${intro} ${label}${topics.slice(0, n).join(", ")}.`.trim()
    let n = topics.length
    while (n > 0 && join(n).length > LONGEST) n--
    return n > 0 ? join(n) : intro
}

// 해시·잡다한 파라미터를 뺀 정규화 URL. subpath는 "algo/<slug>" | "section/<key>" | 없음(홈),
// 한국어는 앞에 ko/를 붙인다.
export function pageUrl(lang: Lang, subpath?: string): string {
    const path = subpath !== undefined ? `${subpath}/` : ""
    return `${ORIGIN}${BASE_PATH}${lang === "ko" ? "ko/" : ""}${path}`
}

declare global {
    interface Window {
        gtag?: (...args: unknown[]) => void
    }
}

// SPA 라우트 변경마다 GA4 page_view를 직접 보낸다 (index.html은 send_page_view: false).
// 로컬 개발 트래픽은 집계를 오염시키므로 배포 호스트에서만 보낸다.
function trackPageView(title: string) {
    if (!window.location.hostname.endsWith("github.io")) return
    window.gtag?.("event", "page_view", {
        page_title: title,
        page_location: window.location.href,
        page_path: window.location.pathname + window.location.search,
    })
}

export interface PageMeta {
    title: string
    description: string
    lang: Lang
    // 정규화 URL의 하위 경로 ("algo/astar" 등). 없으면 홈.
    subpath?: string
    // TechArticle JSON-LD의 about 목록 (본문 h2 제목들).
    topics?: string[]
}

type Attributes = Record<string, string>

// 문서 머리글. 화면은 이 값으로 태그를 고치고, scripts/prerender.mjs는 같은 값을 HTML에 적는다.
export interface Head {
    title: string
    lang: Lang
    url: string
    tags: Array<[tag: "meta" | "link", key: Attributes, value: Attributes]>
    data: object
}

export function headOf({title, description, lang, subpath, topics}: PageMeta): Head {
    const url = pageUrl(lang, subpath)
    const [en, ko] = [pageUrl("en", subpath), pageUrl("ko", subpath)]
    const [locale, other] = lang === "ko" ? ["ko_KR", "en_US"] : ["en_US", "ko_KR"]
    const tags: Head["tags"] = [
        ["meta", {name: "description"}, {content: description}],
        ["meta", {property: "og:type"}, {content: subpath ? "article" : "website"}],
        ["meta", {property: "og:locale"}, {content: locale}],
        ["meta", {property: "og:locale:alternate"}, {content: other}],
        ["meta", {property: "og:title"}, {content: title}],
        ["meta", {property: "og:description"}, {content: description}],
        ["meta", {property: "og:url"}, {content: url}],
        ["meta", {name: "twitter:title"}, {content: title}],
        ["meta", {name: "twitter:description"}, {content: description}],
        ["link", {rel: "canonical"}, {href: url}],
        ["link", {rel: "alternate", hreflang: "en"}, {href: en}],
        ["link", {rel: "alternate", hreflang: "ko"}, {href: ko}],
        ["link", {rel: "alternate", hreflang: "x-default"}, {href: en}],
    ]
    const data = subpath
        ? {
            "@context": "https://schema.org",
            "@type": "TechArticle",
            headline: title,
            description,
            inLanguage: lang,
            url,
            isPartOf: {
                "@type": "WebSite",
                name: SITE[lang],
                url: pageUrl(lang),
            },
            about: topics ?? [],
        }
        : {
            "@context": "https://schema.org",
            "@type": "LearningResource",
            name: SITE[lang],
            description,
            url,
            inLanguage: ["en", "ko"],
            learningResourceType: "Study notes",
            about: [
                "Robotics", "Navigation", "Path Planning", "Motion Planning",
                "Graph Search", "A*", "Dijkstra", "Sampling-Based Planning", "RRT", "PRM",
            ],
        }
    return {title, lang, url, tags, data}
}

export function applyPageMeta(meta: PageMeta) {
    const {title, lang, tags, data} = headOf(meta)
    document.title = title
    document.documentElement.lang = lang
    for (const [tag, key, value] of tags) set(tag, key, value)
    const script = document.getElementById("page-jsonld")
    if (script) script.textContent = JSON.stringify(data)
    trackPageView(title)
}

const HOME_DESC: Record<Lang, string> = {
    en:
        "Study notes on robot navigation: graph search (A*, D* Lite, JPS), sampling-based planning (RRT*, " +
        "PRM, BIT*) and local planning (DWA, TEB, MPC), in C++ and Python.",
    ko:
        "로봇 navigation 학습 노트. graph search(A*, D* Lite, JPS), sampling-based planning(RRT*, PRM, BIT*), " +
        "local planning(DWA, TEB, MPC)을 시각화와 C++, Python 구현으로 다룬다.",
}

// 알고리즘 → 페이지 메타. 설명은 한 줄 소개(내용 요약) + 주요 절 제목으로 만든다.
export function algoMeta(lang: Lang, algo?: IAlgoData): PageMeta {
    if (!algo) {
        return {title: SITE[lang], description: HOME_DESC[lang], lang}
    }
    const title = pick(lang, algo.title)
    const blurb = ALGO_BLURBS.find((b) => b.slug === algo.slug)?.blurb
    const topicList = (algo.sections ?? []).map((s) => pick(lang, s))
    const intro = blurb ? pick(lang, blurb) : ""
    return {
        title: `${title} · ${SITE[lang]}`,
        description: describe(lang, intro, topicList),
        lang,
        subpath: `algo/${algo.slug}`,
        topics: topicList,
    }
}

// 중분류 소개 → 페이지 메타. 설명은 본문 h2 제목으로 만든다.
export function categoryMeta(lang: Lang, intro: ICategoryIntro): PageMeta {
    const category = CATEGORIES.find((c) => c.key === intro.key)!
    const title = pick(lang, category.title)
    const topicList = intro.sections.map((s) => pick(lang, s))
    return {
        title: `${title} · ${SITE[lang]}`,
        description: describe(lang, lang === "ko" ? `${title} 소개.` : `An introduction to ${title.toLowerCase()} for robot navigation.`, topicList),
        lang,
        subpath: `category/${intro.key}`,
        topics: topicList,
    }
}

// 대분류 소개 → 페이지 메타. 설명은 대분류 한 줄 소개 + 본문 h2 제목으로 만든다.
export function sectionMeta(lang: Lang, intro: ISectionIntro): PageMeta {
    const section = SECTIONS.find((s) => s.key === intro.key)!
    const title = pick(lang, section.title)
    const topicList = intro.sections.map((s) => pick(lang, s))
    return {
        title: `${title} · ${SITE[lang]}`,
        description: describe(lang, pick(lang, section.desc), topicList),
        lang,
        subpath: `section/${intro.key}`,
        topics: topicList,
    }
}
