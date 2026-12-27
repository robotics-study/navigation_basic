import {GridMap} from "../grid";
import {TraceEvent} from "../trace/types";
import {NumpyRandom} from "./numpy_rng";
import {Point, SamplingGrid} from "./sampling_space";
import {informedSample} from "./informed_rrt_star";
import {rggRadius} from "./prm";
import {LexHeap} from "./lex_heap";
import {edgeKey, radiusNeighbors} from "./radius_graph";

// 브라우저 live demo용 AIT* — Adaptively Informed Trees (Strub & Gammell 2020).
// 저장소 python 구현을 연산 순서·RNG·tie-break·이벤트 순서까지 그대로 미러한다.
// BIT*와의 차이는 cost-to-go heuristic이다: BIT*는 직선거리 h_hat(x)=‖x−goal‖를
// 쓰는데, AIT*는 현재 sample 그래프(RGG) 위 goal로부터의 reverse Dijkstra로 h_hat을
// 만든다. 벽을 우회하는 실제 연결성을 반영한 문제 맞춤 heuristic이다. 게다가
// forward search가 충돌로 무효라고 밝힌 edge는 invalid_edges에 영구히 쌓여, 다음
// batch의 reverse search가 도는 그래프에서 빠진다. 곧 heuristic이 발견된 장애물에
// 맞춰 스스로 repair된다 (Strub & Gammell 2020, ICRA; 확장 IJRR 2022).
//
// sample은 두 RNG 스트림에서 나온다: 아직 해가 없으면 map RNG(space.sample())로
// 전 공간을, 해가 생기면 planner RNG로 informed 타원 안을 뽑는다. informed_sample이
// 두 스트림을 나눠 쓰므로 같은 seed면 python demo와 sample·edge·확장 수까지 일치한다.
export interface AITStarOptions {
    map: GridMap;
    start: Point;
    goal: Point;
    batchSize: number;
    maxBatches: number;
    gamma: number;
    seed: number;
}

// 알고리즘 한 번 실행의 산출물. 이벤트열은 재생·parity용이고, 나머지 셋은 sandbox가
// heuristic 품질을 읽는 값이다: 마지막 batch의 reverse heuristic이 시작점에서 보는
// cost-to-go(장애물 인지) vs 직선거리(BIT* 방식) vs 찾은 최선 경로의 비용.
interface AITStarResult {
    events: TraceEvent[];
    reverseHStart: number;
    straightHStart: number;
    optimal: number;
    success: boolean;
}

const INF = Infinity

// 적응형 cost-to-go heuristic: goal에서 RGG(invalid edge 제외) 위로 도는 Dijkstra.
// 낙관적이다 — 남은 edge가 충돌 없다고 가정하며 collision checking은 하지 않는다. 검증은
// forward search의 몫이고, 그 발견이 다음 batch의 이 그래프를 좁힌다 (Strub & Gammell 2020).
function reverseSearch(
    space: SamplingGrid, points: Point[], nbr: number[][],
    invalidEdges: Set<string>, goalIdx: number,
): number[] {
    const n = points.length
    const h = new Array<number>(n).fill(INF)
    const settled = new Array<boolean>(n).fill(false)
    h[goalIdx] = 0
    const heap = new LexHeap<[number, number]>()
    heap.push([0, goalIdx])
    while (heap.size > 0) {
        const [, u] = heap.pop()
        if (settled[u]) continue
        settled[u] = true
        for (const w of nbr[u]) {
            if (invalidEdges.has(edgeKey(u, w))) continue
            const nd = h[u] + space.distance(points[u], points[w])
            if (nd < h[w]) {
                h[w] = nd
                heap.push([nd, w])
            }
        }
    }
    return h
}

// AIT* 한 번 실행 — 이벤트열과 함께, 마지막 batch의 시작점 reverse heuristic을 돌려준다.
// runAITStar / aitStarReadout이 공유하는 코어라 두 진입점의 로직이 갈라지지 않는다.
function aitStar(opts: AITStarOptions): AITStarResult {
    const {map, start, goal, batchSize, maxBatches, gamma, seed} = opts
    const space = new SamplingGrid(map, seed)
    // planner 자체 draw(informed 타원)용 스트림 — map RNG와 분리되지만 같은 seed다.
    const rng = new NumpyRandom(seed)
    const events: TraceEvent[] = []
    let seq = 0
    const emit = (ev: Omit<TraceEvent, "seq">) => events.push({seq: seq++, ...ev})
    emit({event: "planning_started", algorithm: "ait_star",
          params: {batch_size: batchSize, max_batches: maxBatches, gamma, seed}})

    const goalIdx = 1
    const points: Point[] = [start, goal]     // 0 = start (root), 1 = goal
    const invalidEdges = new Set<string>()    // batch를 넘어 자라는 적응형 feedback
    // 경로를 비용과 함께 보관한다. 줄어드는 RGG 반경이 최선 경로의 edge를 뺄 수 있어,
    // 뒤 batch의 트리에는 더 나쁜 경로만 남을 수 있다.
    let cBest = INF
    let bestPath: number[][] = []
    let expanded = 0
    // 마지막 batch의 reverse heuristic이 시작점에서 본 cost-to-go (sandbox readout).
    let reverseHStart = space.distance(start, goal)

    const reconstruct = (parent: number[], goalNode: number): number[][] => {
        const path: number[][] = []
        let node = goalNode
        while (node !== -1) {
            path.push([points[node][0], points[node][1]])
            node = parent[node]
        }
        path.reverse()
        return path
    }

    for (let batch = 0; batch < maxBatches; batch++) {
        // --- 1. RGG를 키운다 (해가 생기면 informed) ---------------------------
        let drawn = 0
        for (let attempt = 0; attempt < batchSize * 40; attempt++) {
            if (drawn >= batchSize) break
            const q = informedSample(space, start, goal, cBest, rng)
            if (!space.isStateValid(q)) continue
            points.push(q)
            drawn++
            emit({event: "sample_drawn", state: [q[0], q[1]]})
        }

        const n = points.length
        const radius = rggRadius(gamma, n)
        const nbr = radiusNeighbors(space, points, radius)

        // --- 2+3. invalid edge를 뺀 그래프 위 reverse search = 적응형 heuristic -------
        const hHat = reverseSearch(space, points, nbr, invalidEdges, goalIdx)
        if (hHat[0] < INF) reverseHStart = hHat[0]

        // --- 4. g + h_hat을 키로 하는 forward A*, 각 edge를 lazy 검증 ------------
        const g = new Array<number>(n).fill(INF)
        g[0] = 0
        const parent = new Array<number>(n).fill(-1)
        const closed = new Array<boolean>(n).fill(false)
        const openHeap = new LexHeap<[number, number]>()
        openHeap.push([hHat[0], 0])
        while (openHeap.size > 0) {
            const [key, v] = openHeap.pop()
            // Lazy 삭제: 더 싼 g[v]로 대체된 낡은 항목을 건너뛴다 (BIT*가 vertex
            // queue에 쓰는 것과 같은 수법).
            if (closed[v] || key > g[v] + hHat[v] + 1e-9) continue
            closed[v] = true
            expanded++
            for (const x of nbr[v]) {
                if (invalidEdges.has(edgeKey(v, x))) continue
                const d = space.distance(points[v], points[x])
                if (!space.isMotionValid(points[v], points[x])) {
                    // invalid edge 발견: 이후 모든 batch의 reverse search에서 제외한다 — AIT*의
                    // 적응형 feedback 루프다.
                    invalidEdges.add(edgeKey(v, x))
                    continue
                }
                const newG = g[v] + d
                if (newG < g[x]) {
                    const first = g[x] === INF
                    g[x] = newG
                    parent[x] = v
                    // candidate_evaluated는 실행 가능하고 개선되는 edge에만 방출한다
                    // (relax한 이웃 전부가 아니라). batch마다 그래프를 다시 세우는 이
                    // 구현에서 trace가 replay.py로 재생 가능한 규모를 유지하게 한다.
                    emit({event: "candidate_evaluated", state: [points[x][0], points[x][1]],
                          cost: newG})
                    if (first) {
                        emit({event: "edge_added", state: [points[x][0], points[x][1]],
                              parent: [points[v][0], points[v][1]], cost: d})
                    } else {
                        emit({event: "rewire", state: [points[x][0], points[x][1]],
                              parent: [points[v][0], points[v][1]]})
                    }
                    openHeap.push([newG + hHat[x], x])
                    if (x === goalIdx && newG < cBest) {
                        cBest = newG
                        bestPath = reconstruct(parent, goalIdx)
                        emit({event: "path_found", path: bestPath, cost: newG})
                    }
                }
            }
        }
    }

    const n = points.length
    const success = cBest < INF
    let cost = 0
    for (let i = 1; i < bestPath.length; i++) {
        cost += Math.hypot(
            bestPath[i][0] - bestPath[i - 1][0], bestPath[i][1] - bestPath[i - 1][1])
    }
    emit({
        event: "planning_finished",
        success,
        metrics: {path_cost: success ? cost : 0, expanded_nodes: expanded,
                  samples: n, tree_size: n},
    })
    return {
        events,
        reverseHStart,
        straightHStart: space.distance(start, goal),
        optimal: success ? cost : 0,
        success,
    }
}

export function runAITStar(opts: AITStarOptions): TraceEvent[] {
    return aitStar(opts).events
}

// sandbox 전용: heuristic 품질 readout. reverse(장애물 인지) heuristic이 시작점에서
// 보는 cost-to-go를 직선거리·실제 최적 비용과 나란히 재려고 스칼라만 뽑는다.
export function aitStarReadout(
    opts: AITStarOptions,
): {straightH: number; reverseH: number; optimal: number; success: boolean} {
    const r = aitStar(opts)
    return {straightH: r.straightHStart, reverseH: r.reverseHStart,
            optimal: r.optimal, success: r.success}
}
