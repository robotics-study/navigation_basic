export interface SpeedTick { pose: [number, number, number]; v?: number }

const HEX = /^#[0-9a-fA-F]{6}$/

const mix = (a: string, b: string, f: number): string => {
    const [pa, pb] = [a, b].map((hex) => [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16)))
    return `#${pa.map((v, i) => Math.round(v + (pb[i] - v) * f).toString(16).padStart(2, "0")).join("")}`
}

// 지나온 길의 점마다의 색. 느리게 지난 곳일수록 slow 쪽으로 옅어진다. 굵기를 속도에 비례시키면
// 선이 두꺼워졌다 얇아졌다 해 렌더링 결함처럼 읽히므로 색으로만 나타낸다.
export const speedTints = (trail: SpeedTick[], color: string, slow: string, vmax: number): string[] =>
    trail.map(({v}) => {
        const f = vmax > 0 && v !== undefined ? Math.min(1, v / vmax) : 1
        return f < 1 && HEX.test(color) && HEX.test(slow) ? mix(slow, color, 0.25 + 0.75 * f) : color
    })
