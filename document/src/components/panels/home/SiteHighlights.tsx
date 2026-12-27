import algorithms from "../../../pages/algorithms";
import {useTr} from "../../../libs/i18n";

// 홈에서 "이 사이트가 무엇인가"를 사실만으로 세우는 카드 줄. 알고리즘 수는 registry에서
// 직접 세어(contents 있는 항목) 하드코딩 드리프트를 막는다.
const SiteHighlights = () => {
    const t = useTr()
    const ready = algorithms.filter((a) => a.contents)
    const search = ready.filter((a) => a.category === "search").length
    const sampling = ready.filter((a) => a.category === "sampling").length
    const total = ready.length

    const cards: Array<{kicker: string; title: string; desc: string}> = [
        {
            kicker: t(`${total} algorithms`, `${total}개 알고리즘`),
            title: t("Single-robot planning, in order of development", "단일 로봇 planning을 발전 순서대로"),
            desc: t(
                `${search} graph-search and ${sampling} sampling planners for global planning, ` +
                "plus reactive avoidance and path tracking for local planning. Each page builds " +
                "on the one before it. Multi-robot coordination lives in the sibling MRMP study.",
                `${search}개의 graph-search와 ${sampling}개의 sampling planner로 global planning을, ` +
                "장애물 회피와 경로 추종으로 local planning을 다룬다. 뒤 페이지는 앞 페이지의 내용을 " +
                "바탕으로 한다. 여러 로봇의 조율은 자매 저장소 MRMP에서 다룬다.",
            ),
        },
        {
            kicker: t("proofs", "증명"),
            title: t("Properties with proofs", "성질과 증명"),
            desc: t(
                "Optimality, completeness, and complexity claims come with step-by-step proofs.",
                "최적성, completeness, 복잡도를 단계별로 증명한다.",
            ),
        },
        {
            kicker: t("live demos", "live demo"),
            title: t("Experiment on every page", "모든 페이지에서 직접 실험"),
            desc: t(
                "Draw walls, drag start and goal, or move the parameter sliders, and the planner runs again.",
                "벽을 그리거나, start/goal을 옮기거나, 파라미터를 조절하면 planner가 바로 다시 계산한다.",
            ),
        },
        {
            kicker: t("full source", "전체 소스"),
            title: t("C++ and Python source", "C++·Python 구현"),
            desc: t(
                "Each page ends with the full C++ and Python source.",
                "각 페이지 끝에 C++과 Python 구현 전체를 싣는다.",
            ),
        },
    ]

    return (
        <div className="grid gap-4 sm:grid-cols-2 mb-12">
            {cards.map((c) => (
                <div key={c.title}
                     className="flex flex-col gap-2 rounded-[var(--radius)] border border-border bg-surface p-5 shadow-card">
                    <span className="text-xs font-bold uppercase tracking-wider"
                          style={{color: "var(--accent)"}}>{c.kicker}</span>
                    <span className="font-semibold" style={{fontSize: "1.02rem"}}>{c.title}</span>
                    <p className="m-0 text-sm text-muted leading-relaxed">{c.desc}</p>
                </div>
            ))}
        </div>
    )
}

export default SiteHighlights
