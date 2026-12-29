import {createContext, ReactNode, useCallback, useContext, useEffect} from "react";
import {useLocation, useNavigate} from "react-router-dom";
import {Localized} from "../../types/global";
import {Lang, splitLang, withLang} from "./url";

export type {Lang} from "./url"

// index.html의 스크립트도 이 이름으로 읽는다.
const STORE_KEY = "mr-lang"

interface LangContextValue {
    lang: Lang
    setLang: (lang: Lang) => void
}

const LangContext = createContext<LangContextValue>({lang: "en", setLang: () => {}})

// 언어는 주소가 정한다. 예전 주소(?lang=ko)와 저장값, 브라우저 언어는 index.html의 스크립트가 처음 열 때 주소로 바꾼다.
export function LangProvider({children}: {children: ReactNode}) {
    const {pathname, search, hash} = useLocation()
    const navigate = useNavigate()
    const {lang, path} = splitLang(pathname)

    // <html lang>을 실제 언어에 맞춰 접근성/크롤러 신호를 정확히 준다. 선택값도 저장.
    useEffect(() => {
        document.documentElement.lang = lang
        try {
            localStorage.setItem(STORE_KEY, lang)
        } catch {
            // 저장할 수 없는 환경에서도 주소만으로 언어가 유지된다.
        }
    }, [lang])

    const setLang = useCallback((next: Lang) => {
        navigate({pathname: withLang(next, path), search, hash})
    }, [navigate, path, search, hash])

    return <LangContext.Provider value={{lang, setLang}}>{children}</LangContext.Provider>
}

export const useLang = () => useContext(LangContext)

// 문자열 prop(캡션·placeholder·aria-label 등) 번역용. t("English", "한국어").
export const useTr = () => {
    const {lang} = useLang()
    return (en: string, ko: string) => (lang === "ko" ? ko : en)
}

// Localized 메타데이터에서 현재 언어 값을 뽑는다 (컨텍스트 밖의 순수 함수 — search/seo 용).
export function pick<T>(lang: Lang, value: Localized<T>): T {
    return lang === "ko" ? value.ko : value.en
}

// 본문 블록(문단·헤딩·리스트) 번역용. 언어에 맞는 노드만 렌더한다.
export const T = ({en, ko}: {en: ReactNode; ko: ReactNode}) => {
    const {lang} = useLang()
    return <>{lang === "ko" ? ko : en}</>
}
