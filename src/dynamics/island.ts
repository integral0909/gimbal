/**
 * Union-find over integer ids with path halving and union by size.
 * Used to group bodies that touch or are jointed into islands.
 */
export class UnionFind {
  private parent: Int32Array = new Int32Array(0);
  private size: Int32Array = new Int32Array(0);

  reset(n: number): void {
    if (this.parent.length < n) {
      this.parent = new Int32Array(Math.max(n, this.parent.length * 2));
      this.size = new Int32Array(this.parent.length);
    }
    for (let i = 0; i < n; i++) {
      this.parent[i] = i;
      this.size[i] = 1;
    }
  }

  find(i: number): number {
    const p = this.parent;
    while (p[i] !== i) {
      p[i] = p[p[i]];
      i = p[i];
    }
    return i;
  }

  union(a: number, b: number): void {
    let ra = this.find(a);
    let rb = this.find(b);
    if (ra === rb) return;
    // Union by size; ties go to the smaller index so results are deterministic.
    if (this.size[ra] < this.size[rb] || (this.size[ra] === this.size[rb] && rb < ra)) {
      const t = ra;
      ra = rb;
      rb = t;
    }
    this.parent[rb] = ra;
    this.size[ra] += this.size[rb];
  }
}

/** Bodies, contact pairs and joints that are solved together. */
export class Island<B, P, J> {
  readonly bodies: B[] = [];
  readonly pairs: P[] = [];
  readonly joints: J[] = [];

  clear(): void {
    this.bodies.length = 0;
    this.pairs.length = 0;
    this.joints.length = 0;
  }
}
