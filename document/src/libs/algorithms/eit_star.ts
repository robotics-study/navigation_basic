import {GridMap} from "../grid";
import {TraceEvent} from "../trace/types";
import {NumpyRandom} from "./numpy_rng";
import {Point, SamplingGrid} from "./sampling_space";
import {informedSample} from "./informed_rrt_star";
import {pathLength} from "./rrt";
import {rggRadius} from "./prm";
import {LexHeap} from "./lex_heap";
import {pyRound} from "./py_math";
import {edgeKey, radiusNeighbors} from "./radius_graph";

// 브라우저 live demo용 EIT* — Effort Informed Trees (Strub & Gammell 2022, IJRR).
// 저장소 python 구현을 연산 순서·RNG draw 순서·tie-break·이벤트 순서까지 그대로
// 미러한다. EIT*는 AIT*를 확장한다: AIT*처럼 sample 그래프(RGG) 위 goal로부터의 reverse
// 탐색으로 cost-to-go heuristic ĥ을 만들되, 여기에 두 번째 reverse search를 더해 남은
// 경로의 **검증 노력**(effort, collision checking sub-segment 수) ê까지 추정한다. 이 구현의
// forward best-first는 lexicographic (g+ĥ, effort_g+ê)로 정렬해 비용이 같은 후보들 사이에서 더
// 싸게 collision checking되는 쪽을 먼저 본다. 고차원·검사 비용이 큰 공간에서는 그래프 탐색이 아니라
// collision checking이 런타임을 지배한다는 관찰이 동기다 (Strub & Gammell 2022).
//
// 저장소 단순화: reverse search는 batch마다 누적 sample 위에서 처음부터 다시 계산한다 (원
// 논문의 LPA* incremental repair가 아니다). ĥ과 ê는 각각 독립적인 단일 기준 Dijkstra 두 번에서
// 나온다 (논문의 통합 처리가 아니다). 논문의 forward search는 첫 해를 찾을 때까지 남은
// effort가 가장 작은 edge부터 보지만, 여기서는 항상 비용 순이고 effort는 tie-break로만
// 쓴다. effort는 dist/step_size 이산화 proxy다. batch를 넘어 남는 것은 sample, 최선 해,
// 영구 invalid edge 집합이다.
//
// sample은 두 numpy PCG64 스트림에서 나온다: 아직 해가 없으면 map RNG(space.sample()),
// 해가 생기면 planner RNG로 informed 타원 안. 같은 seed면 python demo와 sample·edge·확장
// 수까지 일치한다.
export interface EITStarOptions {
    map: GridMap;
    start: Point;
    goal: Point;
    batchSize: number;
    maxBatches: number;
    gamma: number;
    stepSize: number;
    seed: number;
}

// 알고리즘 한 번 실행의 산출물. 이벤트열은 재생·parity용이고, readout 스칼라는 sandbox가
// EIT*가 쓰는 두 reverse heuristic의 값이다: 시작점에서 본 cost-to-go ĥ(meters)과
// effort-to-go ê(collision checking segment 수), 장애물을 못 보는 직선거리 effort 추정, 그리고
// 찾은 최선 경로의 비용·effort.
interface EITStarResult {
    events: TraceEvent[];
    costToGoStart: number;
    effortToGoStart: number;
    straightEffort: number;
    pathCost: number;
    pathEffort: number;
    success: boolean;
}

const INF = Infinity

// edge (a,b)의 effort: step_size 크기 sub-segment 몇 개를 이산화 검증기가 검사하는가.
// SamplingSpace의 distance만 읽는 capability-free proxy다 (Strub & Gammell 2022).
const edgeEffort = (space: SamplingGrid, a: Point, b: Point, step: number): number =>
    Math.max(1, pyRound(space.distance(a, b) / step))

// goal로부터 고정 무향 그래프 위 단일 기준 Dijkstra. EIT*는 이것을 goal에서 두 번 부른다
// (거리 가중치로 ĥ, effort 가중치로 ê) — 두 reverse heuristic을 독립적으로 세운다.
function dijkstraFrom(adjacency: number[][], weight: number[][], source: number): number[] {
    const n = adjacency.length
    const dist = new Array<number>(n).fill(INF)
    dist[source] = 0
    const heap = new LexHeap<[number, number]>()
    heap.push([0, source])
    while (heap.size > 0) {
        const [d, u] = heap.pop()
        if (d > dist[u]) continue
        const adjU = adjacency[u]
        const wU = weight[u]
        for (let k = 0; k < adjU.length; k++) {
            const v = adjU[k]
            const nd = d + wU[k]
            if (nd < dist[v]) {
                dist[v] = nd
                heap.push([nd, v])
            }
        }
    }
    return dist
}

// EIT* 한 번 실행 — 이벤트열과 함께 sandbox readout 스칼라를 돌려준다.
// runEITStar / eitStarReadout이 공유하는 코어라 두 진입점의 로직이 갈라지지 않는다.
function eitStar(opts: EITStarOptions): EITStarResult {
    const {map, start, goal, batchSize, maxBatches, gamma, stepSize, seed} = opts
    const space = new SamplingGrid(map, seed)
    // planner 자체 draw(informed 타원)용 스트림 — map RNG와 분리되지만 같은 seed다.
    const rng = new NumpyRandom(seed)
    const events: TraceEvent[] = []
    let seq = 0
    const emit = (ev: Omit<TraceEvent, "seq">) => events.push({seq: seq++, ...ev})
    emit({event: "planning_started", algorithm: "eit_star",
          params: {batch_size: batchSize, max_batches: maxBatches, gamma,
                   step_size: stepSize, seed}})

    const startIdx = 0
    const goalIdx = 1
    const points: Point[] = [start, goal]     // 0 = start (root), 1 = goal
    const invalidEdges = new Set<string>()    // batch를 넘어 자라는 적응형 feedback
    let cBest = INF
    // 최선 해의 비용·effort와 경로. 줄어드는 RGG 반경이 최선 경로의 edge를 뺄 수 있어,
    // 뒤 batch의 트리에는 더 나쁜 경로만 남을 수 있으므로 경로도 보관한다.
    let bestCost = INF
    let bestEffort = INF
    let bestPath: number[][] = []
    let expanded = 0
    // 마지막 batch의 reverse heuristic이 시작점에서 본 값 (sandbox readout).
    let costToGoStart = space.distance(start, goal)
    let effortToGoStart = edgeEffort(space, start, goal, stepSize)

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

        // --- 2. invalid edge를 뺀 필터 그래프 + 거리/effort 병렬 가중치 ------------
        const adjacency: number[][] = Array.from({length: n}, () => [])
        const distW: number[][] = Array.from({length: n}, () => [])
        const effW: number[][] = Array.from({length: n}, () => [])
        for (let u = 0; u < n; u++) {
            for (const v of nbr[u]) {
                if (invalidEdges.has(edgeKey(u, v))) continue
                adjacency[u].push(v)
                distW[u].push(space.distance(points[u], points[v]))
                effW[u].push(edgeEffort(space, points[u], points[v], stepSize))
            }
        }

        // --- 3. reverse search: goal로부터 독립 Dijkstra 두 번 (ĥ, ê) -------------
        const hHat = dijkstraFrom(adjacency, distW, goalIdx)
        const eHat = dijkstraFrom(adjacency, effW, goalIdx)
        if (hHat[startIdx] < INF) costToGoStart = hHat[startIdx]
        if (eHat[startIdx] < INF) effortToGoStart = eHat[startIdx]

        // --- 4. forward search: (비용, effort) lexicographic lazy-deletion best-first ------
        const g = new Array<number>(n).fill(INF)
        const effortG = new Array<number>(n).fill(INF)
        const parent = new Array<number>(n).fill(-1)
        const closed = new Array<boolean>(n).fill(false)
        g[startIdx] = 0
        effortG[startIdx] = 0
        // 힙 key: (g+ĥ, effort_g+ê, idx). 비용이 1차, effort가 tie-break다.
        // (비용, effort, index) 순. 비용이 같으면 effort가 작은 쪽을 먼저 꺼낸다.
        const heap = new LexHeap<[number, number, number]>()
        heap.push([hHat[startIdx], eHat[startIdx], startIdx])

        while (heap.size > 0) {
            const [, , v] = heap.pop()
            if (closed[v]) continue
            closed[v] = true
            expanded++
            for (const x of adjacency[v]) {
                const d = space.distance(points[v], points[x])
                if (!space.isMotionValid(points[v], points[x])) {
                    // invalid edge 발견: 이후 모든 batch의 reverse search에서 제외한다 — 적응형 feedback.
                    invalidEdges.add(edgeKey(v, x))
                    continue
                }
                const newG = g[v] + d
                const newEffort = effortG[v] + edgeEffort(space, points[v], points[x], stepSize)
                // lexicographic 채택: 비용이 1차, 누적 effort가 tie-break. 힙 정렬과 일관된다.
                if (newG < g[x] || (newG === g[x] && newEffort < effortG[x])) {
                    const first = parent[x] === -1
                    g[x] = newG
                    effortG[x] = newEffort
                    parent[x] = v
                    closed[x] = false  // 개선됨: 이번 batch에서 재확장 허용
                    heap.push([newG + hHat[x], newEffort + eHat[x], x])
                    // candidate_evaluated는 실행 가능하고 개선되는 edge에만 방출한다
                    // (relax한 이웃 전부가 아니라). batch마다 그래프를 다시 세우는 이
                    // 구현에서 trace가 replay 가능한 규모를 유지하게 한다.
                    emit({event: "candidate_evaluated", state: [points[x][0], points[x][1]],
                          cost: newG})
                    if (first) {
                        emit({event: "edge_added", state: [points[x][0], points[x][1]],
                              parent: [points[v][0], points[v][1]], cost: d})
                    } else {
                        emit({event: "rewire", state: [points[x][0], points[x][1]],
                              parent: [points[v][0], points[v][1]]})
                    }
                    if (x === goalIdx && newG < cBest) {
                        cBest = newG
                        emit({event: "path_found", path: reconstruct(parent, goalIdx), cost: newG})
                    }
                }
            }
        }

        // batch가 끝난 뒤 비교해, 비용이 같고 effort만 줄어든 경우도 반영한다.
        const cost = g[goalIdx]
        const effort = effortG[goalIdx]
        if (cost < bestCost || (cost === bestCost && effort < bestEffort)) {
            bestCost = cost
            bestEffort = effort
            bestPath = reconstruct(parent, goalIdx)
        }
    }

    const n = points.length
    const success = bestCost < INF
    let pathCost = 0
    let pathEffort = 0
    if (success) {
        pathCost = pathLength(space, bestPath.map((p) => [p[0], p[1]] as Point))
        for (let i = 1; i < bestPath.length; i++) {
            pathEffort += edgeEffort(
                space, bestPath[i - 1] as Point, bestPath[i] as Point, stepSize)
        }
        emit({event: "path_found", path: bestPath, cost: pathCost})
    }
    emit({
        event: "planning_finished",
        success,
        metrics: {path_cost: success ? pathCost : 0, expanded_nodes: expanded,
                  samples: n, tree_size: n},
    })
    return {
        events,
        costToGoStart,
        effortToGoStart,
        straightEffort: edgeEffort(space, start, goal, stepSize),
        pathCost: success ? pathCost : 0,
        pathEffort: success ? pathEffort : 0,
        success,
    }
}

export function runEITStar(opts: EITStarOptions): TraceEvent[] {
    return eitStar(opts).events
}

// sandbox 전용: EIT*의 두 reverse heuristic readout. 시작점에서 본 cost-to-go ĥ과
// effort-to-go ê(장애물을 우회한 collision checking segment 수)를, 장애물을 못 보는 직선거리
// effort 추정 및 실제 현재 해의 비용·effort와 나란히 재려고 스칼라만 뽑는다.
export function eitStarReadout(opts: EITStarOptions): {
    costToGo: number; effortToGo: number; straightEffort: number;
    pathCost: number; pathEffort: number; success: boolean;
} {
    const r = eitStar(opts)
    return {costToGo: r.costToGoStart, effortToGo: r.effortToGoStart,
            straightEffort: r.straightEffort, pathCost: r.pathCost,
            pathEffort: r.pathEffort, success: r.success}
}
