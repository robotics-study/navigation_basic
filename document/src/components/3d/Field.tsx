import {lazy, Suspense} from "react"

// grid 지도 위의 3D 장면. 부르는 쪽은 "지금 화면에 있어야 할 것"을 이름 붙은 층으로 넘기고, 층의 객체가
// 바뀐 것만 다시 만든다. 좌표는 모두 world(m)이고, 셀은 (row, col)이며 row 0이 가장 위(y가 큰 쪽)다.
export type XY = [number, number]
export type RowCol = [number, number]

export interface Ground {
    width: number           // 셀 수
    height: number
    resolution: number      // 셀 한 변(m)
    origin: XY              // 왼쪽 아래 모서리
}

interface Look {
    color: string
    opacity?: number
    z?: number              // 바닥에서 띄우는 높이(m)
}

export type Layer = Look & (
    // 셀마다 상자 하나. height가 없으면 바닥에 칠한다.
    | {kind: "cells"; cells: RowCol[]; tints?: string[]; height?: number | number[]}
    | {kind: "line"; points: XY[]; tints?: string[]; width: number; dash?: [number, number]}
    | {kind: "segments"; pairs: Array<[XY, XY]>; width: number}
    | {kind: "dots"; points: XY[]; tints?: string[]; radius: number}
    | {kind: "posts"; points: XY[]; radius: number; height: number}
    | {kind: "areas"; polygons: XY[][]}                          // convex 다각형
    | {kind: "flag"; at: XY; size: number}
)

export interface RobotLayer {
    kind: "robot"
    pose: [number, number, number]
    length: number          // 그릴 몸체의 길이(m)
    color?: string          // 도장 색을 바꾼다. ghost이면 전체를 이 색으로 비쳐 보이게 그린다
    ghost?: boolean
}

export type Layers = Record<string, Layer | RobotLayer | null | undefined | false>

export interface Edit {
    occupied: boolean[]
    onPaintCell?: (row: number, col: number, occupied: boolean) => void
    // 끌어서 옮길 수 있는 점. onMove가 없는 점은 그 위에 벽이 그려지는 것만 막는다.
    handles?: Array<{at: XY; onMove?: (to: XY) => void}>
}

export interface FieldProps {
    ground: Ground
    layers: Layers
    width: number           // 화면 폭(px). 본문이 더 좁으면 그에 맞춰 줄어든다
    label: string
    edit?: Edit
    view?: [XY, XY]         // 화면에 담을 범위의 왼쪽 아래와 오른쪽 위 모서리. 없으면 지도 전체
}

// Husky가 네 모서리까지 꼭 들어가는 원의 반지름에 대한 몸체 길이의 비.
export const INSCRIBED = 1.66

export const circle = ([x, y]: XY, radius: number, n = 48): XY[] =>
    Array.from({length: n + 1}, (_, i): XY => {
        const a = 2 * Math.PI * i / n
        return [x + radius * Math.cos(a), y + radius * Math.sin(a)]
    })

// 두 점을 잇는 폭 width의 띠.
export const strip = ([x0, y0]: XY, [x1, y1]: XY, width: number): XY[] => {
    const length = Math.hypot(x1 - x0, y1 - y0)
    if (length < 1e-9) return []
    const [nx, ny] = [-(y1 - y0) / length * width / 2, (x1 - x0) / length * width / 2]
    return [[x0 + nx, y0 + ny], [x1 + nx, y1 + ny], [x1 - nx, y1 - ny], [x0 - nx, y0 - ny]]
}

// 화살표 하나를 이루는 다각형 둘(자루, 촉).
export const arrow = ([x0, y0]: XY, [x1, y1]: XY, width: number): XY[][] => {
    const length = Math.hypot(x1 - x0, y1 - y0)
    if (length < 1e-9) return []
    const [ux, uy] = [(x1 - x0) / length, (y1 - y0) / length]
    const head = Math.min(3 * width, 0.6 * length)
    const at = (along: number, side: number): XY => [x0 + ux * along - uy * side, y0 + uy * along + ux * side]
    return [
        [at(0, -width / 2), at(length - head, -width / 2), at(length - head, width / 2), at(0, width / 2)],
        [at(length - head, -1.4 * width), at(length, 0), at(length - head, 1.4 * width)],
    ]
}

// 장면이 차지할 화면의 가로세로비. 비스듬히 내려다보므로 지도보다 납작하고, 가까운 변이 조금 넓어 보인다.
// 복도처럼 긴 지도는 화면이 띠가 되지 않게 위아래에 여백을 남긴다.
export const fieldAspect = ([low, high]: [XY, XY]): number =>
    Math.min(3.6, 1.1 * (high[0] - low[0]) / (0.87 * (high[1] - low[1])))

export const wholeOf = ({width, height, resolution, origin: [x, y]}: Ground): [XY, XY] =>
    [[x, y], [x + width * resolution, y + height * resolution]]

// three.js는 3D 장면이 있는 페이지에서만 받는다.
const FieldStage = lazy(() => import("./FieldStage"))

const Field = (props: FieldProps) => (
    <div className="relative bg-surface border border-border rounded-lg overflow-hidden max-w-full"
         style={{width: props.width, aspectRatio: fieldAspect(props.view ?? wholeOf(props.ground))}}>
        <Suspense fallback={null}><FieldStage {...props}/></Suspense>
    </div>
)

export default Field
