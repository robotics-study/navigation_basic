import {MouseEvent, useCallback} from "react";
import {useLocation, useNavigate} from "react-router-dom";
import {AlgoCategory, AlgoSection} from "../../types/global";
import {BASE_PATH, splitLang, withLang} from "./url";

export interface PageLinkProps {
    href: string
    onClick: (e: MouseEvent) => void
}

const algoPath = (slug: string | null) => slug ? `/algo/${slug}/` : "/"
const sectionPath = (key: AlgoSection) => `/section/${key}/`
const categoryPath = (key: AlgoCategory) => `/category/${key}/`

// 페이지 전환 단일 진입점. 알고리즘은 /algo/<slug>, 대분류 소개는 /section/<key>,
// 중분류 소개는 /category/<key> 경로로, 한국어는 그 앞에 /ko를 붙여 나타내고, 섹션 deep link는 #anchor
// 해시로 표현한다. 경로 기반이라 빌드 시 페이지별 정적 셸을 미리 만들 수 있고, 크롤러가
// 페이지마다 다른 메타를 본다. go(null)은 홈(랜딩). anchor가 있으면 TOC가 헤딩에 id를
// 부여한 뒤 해당 위치로 스크롤하고, 없으면 최상단으로 올린다.
export function useAlgoNav() {
    const navigate = useNavigate()
    const location = useLocation()
    const {lang, path} = splitLang(location.pathname)
    const algoMatch = path.match(/^\/algo\/([a-z0-9_]+)/)
    const sectionMatch = path.match(/^\/section\/([a-z]+)/)
    const categoryMatch = path.match(/^\/category\/([a-z]+)/)
    const current = algoMatch ? algoMatch[1] : null
    const currentSection = sectionMatch ? (sectionMatch[1] as AlgoSection) : null
    const currentCategory = categoryMatch ? (categoryMatch[1] as AlgoCategory) : null

    const navigateTo = useCallback((pathname: string, anchor?: string) => {
        navigate({pathname: withLang(lang, pathname), hash: anchor ? `#${anchor}` : ""})
        if (!anchor) window.scrollTo({top: 0, behavior: "instant"})      // 부드럽게 올라가는 동안에는 다음 페이지의 렌더링이 밀린다
    }, [navigate, lang])

    const go = useCallback((slug: string | null, anchor?: string) => {
        navigateTo(algoPath(slug), anchor)
    }, [navigateTo])

    const goSection = useCallback((key: AlgoSection, anchor?: string) => {
        navigateTo(sectionPath(key), anchor)
    }, [navigateTo])

    const goCategory = useCallback((key: AlgoCategory, anchor?: string) => {
        navigateTo(categoryPath(key), anchor)
    }, [navigateTo])

    // <a>에 펼쳐 쓰는 속성. 주소가 있어야 크롤러가 따라가고 새 탭으로 열 수 있다. 보통 클릭만 라우터가 처리한다.
    const link = (pathname: string, done?: () => void): PageLinkProps => ({
        href: BASE_PATH + withLang(lang, pathname),
        onClick: (e) => {
            if (e.metaKey || e.ctrlKey || e.shiftKey || e.altKey) return
            e.preventDefault()
            navigateTo(pathname)
            done?.()
        },
    })
    const toPage = (slug: string | null, done?: () => void) => link(algoPath(slug), done)
    const toSection = (key: AlgoSection, done?: () => void) => link(sectionPath(key), done)
    const toCategory = (key: AlgoCategory, done?: () => void) => link(categoryPath(key), done)

    return {current, currentSection, currentCategory, go, goSection, goCategory, toPage, toSection, toCategory}
}
