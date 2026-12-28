import {RefObject} from "react"
import cn from "../../libs/cn"
import {useTr} from "../../libs/i18n"
import {Move, View} from "./useStage"

// useStage가 그림을 넣을 상자와 시점을 옮기는 버튼. WebGL을 쓸 수 없거나 모델을 받지 못하면 이유를 보여 준다.
const StageBox = ({box, error, label, move, shape = "aspect-[16/10]"}: {
    box: RefObject<HTMLDivElement>; error: string | null; label: string; move: Move; shape?: string
}) => {
    const t = useTr()
    if (error) {
        return <p className="text-sm text-center text-muted py-8">
            {t("The 3D view is not available", "3D 화면을 열 수 없습니다")}: <code>{error}</code>
        </p>
    }
    const buttons: Array<[string, string, (view: View) => void]> = [
        ["←", t("Move left", "왼쪽으로 이동"), (v) => v.pan(-0.08)],
        ["→", t("Move right", "오른쪽으로 이동"), (v) => v.pan(0.08)],
        ["−", t("Zoom out", "축소"), (v) => v.zoom(1 / 1.25)],
        ["+", t("Zoom in", "확대"), (v) => v.zoom(1.25)],
        ["⟲", t("Reset the view", "시점 초기화"), (v) => v.reset()],
    ]
    return (
        <div className={cn("relative w-full overflow-hidden rounded-md", shape)}>
            <div ref={box} role="img" aria-label={label} className="w-full h-full"/>
            <div className="absolute right-1.5 bottom-1.5 flex gap-1">
                {buttons.map(([sign, name, use]) => (
                    <button key={sign} type="button" aria-label={name} title={name} onClick={() => move(use)}
                            className="w-7 h-7 leading-none rounded border border-border bg-surface text-sm text-muted hover:text-[var(--accent)]">
                        {sign}
                    </button>
                ))}
            </div>
        </div>
    )
}

export default StageBox
