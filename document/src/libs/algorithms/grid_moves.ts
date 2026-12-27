import {GridMap, isOccupied} from "../grid";
import {Cell} from "../trace/timeline";

// grid 탐색 엔진들이 함께 쓰는 이웃 열거와 거리. python 쪽은 같은 일을
// OccupancyGrid2D가 한다.
export const SQRT2 = Math.SQRT2;

// 이웃 순서는 python _MOVES_8과 같아야 한다. 순서가 다르면 tie-break가 달라져
// trace가 어긋난다.
const MOVES_8: Array<[number, number, number]> = [
    [-1, 0, 1], [1, 0, 1], [0, -1, 1], [0, 1, 1],
    [-1, -1, SQRT2], [-1, 1, SQRT2], [1, -1, SQRT2], [1, 1, SQRT2],
]

// 8-connected 이웃과 이동 비용. 대각 이동은 양옆 셀이 모두 열려 있어야 한다.
// isBlocked는 맵 밖에서도 true여야 한다.
export function neighbors8(
    isBlocked: (r: number, c: number) => boolean, u: Cell,
): Array<[Cell, number]> {
    const out: Array<[Cell, number]> = []
    for (const [dr, dc, cost] of MOVES_8) {
        const r = u[0] + dr
        const c = u[1] + dc
        if (isBlocked(r, c)) continue
        if (dr !== 0 && dc !== 0 && (isBlocked(r, u[1]) || isBlocked(u[0], c))) continue
        out.push([[r, c], cost])
    }
    return out
}

// 바뀌지 않는 맵에서의 이웃.
export const mapNeighbors8 = (map: GridMap, u: Cell): Array<[Cell, number]> =>
    neighbors8((r, c) => isOccupied(map, r, c), u)

// 연산 순서 (hi - lo) + sqrt(2)*lo는 python heuristic과 같아야 한다. 식을 바꾸면 마지막
// 비트가 달라져 tie-break가 어긋날 수 있다.
export const octile = (a: Cell, b: Cell): number => {
    const dr = Math.abs(a[0] - b[0])
    const dc = Math.abs(a[1] - b[1])
    const lo = Math.min(dr, dc)
    const hi = Math.max(dr, dc)
    return (hi - lo) + SQRT2 * lo
}

// Math.hypot은 엔진마다 마지막 비트가 다를 수 있어 sqrt로 계산한다.
export const euclid = (a: Cell, b: Cell): number => {
    const dr = a[0] - b[0]
    const dc = a[1] - b[1]
    return Math.sqrt(dr * dr + dc * dc)
}

// incremental 탐색(LPA*, D* Lite, AD*)의 두 성분 key와 사전식 비교.
export type Key = [number, number];
export const keyLess = (a: Key, b: Key): boolean =>
    a[0] < b[0] || (a[0] === b[0] && a[1] < b[1])
