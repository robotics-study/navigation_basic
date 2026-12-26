import {RefObject} from "react"
import cn from "../../libs/cn"
import {useTr} from "../../libs/i18n"

// useStage가 그림을 넣을 상자. WebGL을 쓸 수 없거나 모델을 받지 못하면 이유를 보여 준다.
const StageBox = ({box, error, label, shape = "aspect-[16/10]"}: {
    box: RefObject<HTMLDivElement>; error: string | null; label: string; shape?: string
}) => {
    const t = useTr()
    return error
        ? <p className="text-sm text-center text-muted py-8">
            {t("The 3D view is not available", "3D 화면을 열 수 없습니다")}: <code>{error}</code>
        </p>
        : <div ref={box} role="img" aria-label={label} className={cn("w-full overflow-hidden rounded-md", shape)}/>
}

export default StageBox
