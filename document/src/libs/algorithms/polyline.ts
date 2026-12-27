import {pyRound} from "./py_math";
import {Point} from "./sampling_space";

// 경로 추종·band 엔진들이 함께 쓰는 polyline 기하 (python tracking/_path.py와
// band/_geometry.py에 해당).

// 이보다 짧은 구간은 길이 0으로 본다 (제곱 길이 기준).
const SEG_EPS_SQ = 1e-12;

export function sqDist(a: Point, b: Point): number {
    return (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2
}

export function closestPointOnSegment(p: Point, a: Point, b: Point): Point {
    const [ax, ay] = a
    const [bx, by] = b
    const dx = bx - ax, dy = by - ay
    const segLenSq = dx * dx + dy * dy
    if (segLenSq < SEG_EPS_SQ) return a
    const t = Math.max(0, Math.min(1, ((p[0] - ax) * dx + (p[1] - ay) * dy) / segLenSq))
    return [ax + t * dx, ay + t * dy]
}

// 진행 index를 probe에 가장 가까운 구간으로 옮긴다. 앞쪽으로만 움직이게 해, 자기 자신과
// 교차하는 경로에서 이미 지난 구간으로 되돌아가지 않는다. Pure Pursuit는 로봇 중심을,
// Stanley는 전륜축 점을 probe로 쓴다.
export function advanceProgressIndex(path: Point[], probe: Point, startIndex: number): number {
    if (path.length < 2) return startIndex
    let bestIndex = startIndex
    let bestSqDist = Infinity
    for (let i = startIndex; i < path.length - 1; i++) {
        const closest = closestPointOnSegment(probe, path[i], path[i + 1])
        const d = sqDist(probe, closest)
        // 연속한 두 구간은 끝점을 공유하므로 코너 위에서는 동률이 된다. <=로 비교해 뒤쪽
        // 구간을 고르면 코너를 지나며 진행이 계속 앞으로 간다.
        if (d <= bestSqDist) {
            bestSqDist = d
            bestIndex = i
        }
    }
    return bestIndex
}

// 로봇 중심 lookahead 원에서 선분 a->b가 나가는 점(매개변수 t in [0,1]), 없으면 null.
// |a + t*(b-a) - p|^2 = radius^2 (Coulter 1992 sec. 3의 원-직선 교차)을 풀고 큰 근만 쓴다.
export function segmentCircleForwardT(p: Point, a: Point, b: Point, radius: number): number | null {
    const dx = b[0] - a[0], dy = b[1] - a[1]
    const fx = a[0] - p[0], fy = a[1] - p[1]
    const aa = dx * dx + dy * dy
    if (aa < 1e-12) return null
    const bb = 2 * (fx * dx + fy * dy)
    const cc = fx * fx + fy * fy - radius * radius
    const disc = bb * bb - 4 * aa * cc
    if (disc < 0) return null
    // 작은 근은 경로가 원으로 들어오는 점이라 로봇 뒤쪽일 수 있다. 나가는 점이 b를
    // 넘어가면 다음 구간에서 찾는다.
    const t = (-bb + Math.sqrt(disc)) / (2 * aa)
    return t >= 0 && t <= 1 ? t : null
}

export function lookaheadPoint(path: Point[], startIndex: number, robotXy: Point, lookaheadDistance: number): Point {
    for (let i = startIndex; i < path.length - 1; i++) {
        const t = segmentCircleForwardT(robotXy, path[i], path[i + 1], lookaheadDistance)
        if (t !== null) {
            const a = path[i], b = path[i + 1]
            return [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
        }
    }
    // lookahead 원과 만나는 구간이 없으면 남은 경로가 L_d보다 짧은 것이므로 경로 끝을
    // 겨냥한다.
    return path[path.length - 1]
}

// polyline 위 arc-length s 지점(끝에 도달하면 마지막 점으로 clamp).
export function pointAtArcLength(points: Point[], s: number): Point {
    if (points.length === 1 || s <= 0.0) return points[0]
    let remaining = s
    for (let i = 0; i < points.length - 1; i++) {
        const a = points[i], b = points[i + 1]
        const segLen = Math.sqrt(sqDist(a, b))
        if (remaining <= segLen) {
            if (segLen < 1e-12) return a
            const t = remaining / segLen
            return [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
        }
        remaining -= segLen
    }
    return points[points.length - 1]
}

// polyline을 균등 arc-length 간격으로 resampling (시작/끝점 보존). 구간 수는
// max(1, round(total/spacing))이다.
export function resamplePolyline(points: Point[], spacing: number): Point[] {
    if (points.length < 2) return points.slice()
    let total = 0
    for (let i = 0; i < points.length - 1; i++) total += Math.sqrt(sqDist(points[i], points[i + 1]))
    if (total < 1e-12) return [points[0], points[points.length - 1]]
    const nSegments = Math.max(1, pyRound(total / spacing))
    const step = total / nSegments
    const out: Point[] = [points[0]]
    for (let k = 1; k < nSegments; k++) out.push(pointAtArcLength(points, k * step))
    out.push(points[points.length - 1])
    return out
}
