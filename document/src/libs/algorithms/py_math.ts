// python round()와 같은 half-to-even 반올림. JS의 Math.round는 .5를 항상 올린다.
export const pyRound = (x: number): number => {
    const f = Math.floor(x)
    const diff = x - f
    if (diff < 0.5) return f
    if (diff > 0.5) return f + 1
    return f % 2 === 0 ? f : f + 1
}
