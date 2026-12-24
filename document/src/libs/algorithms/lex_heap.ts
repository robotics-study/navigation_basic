// 숫자 튜플을 사전식으로 비교하는 이진 최소 힙. python heapq에 튜플을 넣는 것과 pop
// 순서가 같으려면 튜플이 서로 달라야 하므로, 마지막 성분에 유일한 index를 둔다.
export class LexHeap<T extends number[]> {
    private readonly items: T[] = []

    get size(): number {
        return this.items.length
    }

    peek(): T {
        return this.items[0]
    }

    push(item: T): void {
        const a = this.items
        a.push(item)
        let c = a.length - 1
        while (c > 0) {
            const p = (c - 1) >> 1
            if (!this.less(a[c], a[p])) break;
            [a[c], a[p]] = [a[p], a[c]]
            c = p
        }
    }

    pop(): T {
        const a = this.items
        const top = a[0]
        const last = a.pop()!
        if (a.length === 0) return top
        a[0] = last
        let p = 0
        for (;;) {
            const l = 2 * p + 1
            const r = l + 1
            let m = p
            if (l < a.length && this.less(a[l], a[m])) m = l
            if (r < a.length && this.less(a[r], a[m])) m = r
            if (m === p) return top;
            [a[p], a[m]] = [a[m], a[p]]
            p = m
        }
    }

    private less(x: T, y: T): boolean {
        for (let i = 0; i < x.length; i++) {
            if (x[i] !== y[i]) return x[i] < y[i]
        }
        return false
    }
}
