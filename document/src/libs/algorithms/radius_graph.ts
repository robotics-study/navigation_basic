import {Point, SamplingGrid} from "./sampling_space";

// batch planner들이 함께 쓰는 radius graph.

// 반경 안의 sample 쌍을 잇는 인접 목록. 이웃은 index 오름차순이다.
export function radiusNeighbors(space: SamplingGrid, points: Point[], radius: number): number[][] {
    const n = points.length
    const nbr: number[][] = Array.from({length: n}, () => [])
    for (let i = 0; i < n; i++) {
        const pi = points[i]
        for (let j = i + 1; j < n; j++) {
            if (space.distance(pi, points[j]) <= radius) {
                nbr[i].push(j)
                nbr[j].push(i)
            }
        }
    }
    return nbr
}

// 무향 edge의 key. 어느 방향에서 봐도 같은 edge는 같은 key를 갖는다.
export const edgeKey = (i: number, j: number): string => (i < j ? `${i}-${j}` : `${j}-${i}`)
