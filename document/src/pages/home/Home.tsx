import {ISupportedExample, Localized} from "../../../types/global";
import algorithms from "../algorithms";
import categoryIntros from "../categories";
import {ALGO_BLURBS, CATEGORIES, SECTIONS} from "../algorithms/roadmap";
import BrandLogo from "../../components/BrandLogo";
import HeroSearch from "../../components/panels/HeroSearch";
import SiteHighlights from "../../components/panels/home/SiteHighlights";
import {PageLinkProps, useAlgoNav} from "../../libs/nav";
import {useLang, useTr, pick} from "../../libs/i18n";
import cn from "../../libs/cn";

const REPO = "https://github.com/robotics-study/navigation"

const AlgoCard = ({slug, title, blurb, supportedExample, link}: {
    slug: string
    title: Localized
    blurb?: Localized
    supportedExample?: ISupportedExample
    link?: PageLinkProps
}) => {
    const {lang} = useLang()
    const t = useTr()
    const langs = supportedExample
        ? Object.entries(supportedExample).filter(([, v]) => v).map(([codeLang]) => codeLang)
        : []
    return (
        <div className={cn("doc-card", link ? "clickable" : "dim")}
             onClick={link?.onClick}>
            <div className="dc-head">
                {/* 클릭은 카드가 받는다. */}
                {link ? <a className="dc-title" href={link.href}>{pick(lang, title)}</a>
                    : <span className="dc-title">{pick(lang, title)}</span>}
                {!link && <span className="soon">soon</span>}
            </div>
            {blurb && <p className="dc-blurb">{pick(lang, blurb)}</p>}
            {link && langs.length > 0 && (
                <div className="chips">
                    {langs.map((codeLang) => {
                        const sub = algorithms.find((a) => a.slug === slug)?.category
                        const file = codeLang === "c++"
                            ? `cpp/include/navigation/global_planning/${sub}/${slug}.hpp`
                            : `python/navigation/global_planning/${sub}/${slug}.py`
                        return (
                            <a key={codeLang} className="mini-chip" target="_blank" rel="noreferrer"
                               onClick={(e) => e.stopPropagation()}
                               href={`${REPO}/blob/main/${file}`}>
                                {t(`${codeLang} code`, `${codeLang} 코드`)}
                            </a>
                        )
                    })}
                </div>
            )}
        </div>
    )
}

const Home = () => {
    const {toPage, toSection, toCategory} = useAlgoNav()
    const {lang} = useLang()
    const t = useTr()
    const ready = algorithms.filter((a) => a.contents)
    const first = ready[0]?.slug
    const blurbOf = (slug: string) => ALGO_BLURBS.find((b) => b.slug === slug)?.blurb

    return (
        <main className="lander">
            <div className="lander-top">
                <BrandLogo size={54} gradId="navLanderLogo"/>
                <h1>navigation<span className="wm-dim"> study</span></h1>
                <p className="sub">
                    {t(
                        "Study notes on path-planning algorithms. Each one comes with its derivation, proofs, " +
                        "and C++ and Python source.",
                        "Path planning 알고리즘 학습 노트. 알고리즘마다 유도와 증명, " +
                        "C++·Python 소스를 함께 싣는다.",
                    )}
                </p>
                <div className="lander-chips">
                    <span className="chip">Graph Search</span>
                    <span className="chip">A*</span>
                    <span className="chip">Any-Angle</span>
                    <span className="chip">Sampling</span>
                    <span className="chip">RRT*</span>
                    <span className="chip">Local Planning</span>
                    <span className="chip">C++ / Python</span>
                </div>
                <div className="lander-btns">
                    {first && (
                        <a className="btn btn-primary" {...toPage(first)}>
                            {t("Start reading", "학습 시작")}
                        </a>
                    )}
                    <a className="btn btn-ghost" href={REPO} target="_blank" rel="noopener noreferrer">GitHub</a>
                </div>
            </div>

            <HeroSearch/>

            <SiteHighlights/>

            <div className="lander-cats">
                {SECTIONS.map((sec, si) => {
                    const splitCats = sec.categories.length > 1
                    return (
                        <div key={sec.key} className="lander-cat">
                            <div className="part-head">
                                <h3>
                                    <span className="part-index">{["I", "II"][si]}</span>
                                    {pick(lang, sec.title)}
                                    <a className="part-intro" {...toSection(sec.key)}>
                                        Introduction →
                                    </a>
                                </h3>
                                <p className="part-desc">{pick(lang, sec.desc)}</p>
                            </div>
                            {sec.categories.map((catKey) => {
                                const cat = CATEGORIES.find((c) => c.key === catKey)!
                                const items = algorithms.filter((a) => a.category === catKey)
                                const hasIntro = categoryIntros.some((c) => c.key === catKey)
                                return (
                                    <div key={catKey}>
                                        {splitCats && (
                                            <h4 className="cat-head">
                                                {pick(lang, cat.title)}
                                                {hasIntro && (
                                                    <a className="part-intro"
                                                       {...toCategory(catKey)}>
                                                        Introduction →
                                                    </a>
                                                )}
                                            </h4>
                                        )}
                                        <div className="card-grid">
                                            {items.map((a) => (
                                                <AlgoCard key={a.slug} slug={a.slug} title={a.title}
                                                          blurb={blurbOf(a.slug)}
                                                          supportedExample={a.supportedExample}
                                                          link={a.contents ? toPage(a.slug) : undefined}/>
                                            ))}
                                        </div>
                                    </div>
                                )
                            })}
                        </div>
                    )
                })}
            </div>
        </main>
    )
}

export default Home
