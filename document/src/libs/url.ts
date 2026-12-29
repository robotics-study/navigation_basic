// 배포(GitHub Pages)에서는 /navigation_basic 하위 경로로 서빙된다. dev에서는 루트.
// vite.config의 base 설정과 동일한 규칙 — 라우터 basename·정적 자산 경로가 이 값을 공유한다.
export const BASE_PATH = import.meta.env.PROD ? "/navigation_basic" : ""

export function resolvePath(path: string) {
    return `${BASE_PATH}/${path}`
}

// 한국어 페이지는 같은 경로 앞에 /ko를 붙인 주소에 있다. 언어마다 HTML이 따로 있어야 스크립트를 실행하지 않는
// 크롤러와 링크 미리보기도 그 언어의 제목과 본문을 읽는다.
export type Lang = "en" | "ko"

export function splitLang(pathname: string): {lang: Lang; path: string} {
    const korean = pathname.match(/^\/ko(\/.*)?$/)
    return korean ? {lang: "ko", path: korean[1] ?? "/"} : {lang: "en", path: pathname}
}

export const withLang = (lang: Lang, path: string) => lang === "ko" ? `/ko${path}` : path
