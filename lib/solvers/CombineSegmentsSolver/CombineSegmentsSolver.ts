import { BaseSolver } from "../BaseSolver"
import type { SolvedTracePath, Point } from "../../types"

interface CombineSegmentsSolverInput {
  inputProblem: any
  traces: SolvedTracePath[]
}

interface CombineSegmentsSolverOutput {
  traces: SolvedTracePath[]
}

export class CombineSegmentsSolver extends BaseSolver<
  CombineSegmentsSolverInput,
  CombineSegmentsSolverOutput
> {
  private traces: SolvedTracePath[]
  private readonly DISTANCE_THRESHOLD = 1.0
  private readonly COLLINEARITY_THRESHOLD = 0.1 // radians, ~5.7 degrees

  constructor(input: CombineSegmentsSolverInput) {
    super(input)
    this.traces = JSON.parse(JSON.stringify(input.traces)) // Deep clone
  }

  _step(): void {
    let mergesMade = false

    const tracesByNet = new Map<string, SolvedTracePath[]>()
    for (const trace of this.traces) {
      const netId = trace.net_id || "unknown"
      if (!tracesByNet.has(netId)) {
        tracesByNet.set(netId, [])
      }
      tracesByNet.get(netId)!.push(trace)
    }

    for (const [netId, netTraces] of tracesByNet) {
      const merged = this.mergeSegmentsForNet(netTraces)
      if (merged) {
        mergesMade = true
      }
    }

    if (!mergesMade) {
      this.solved = true
    }
  }

  private mergeSegmentsForNet(netTraces: SolvedTracePath[]): boolean {
    let mergesMade = false
    for (let i = 0; i < netTraces.length; i++) {
      const trace = netTraces[i]
      if (!trace.route || trace.route.length < 2) continue

      for (let j = i + 1; j < netTraces.length; j++) {
        const otherTrace = netTraces[j]
        if (!otherTrace.route || otherTrace.route.length < 2) continue

        const merged = this.tryMergeTraces(trace, otherTrace)
        if (merged) {
          netTraces.splice(j, 1)
          j--
          mergesMade = true
        }
      }
      const simplified = this.simplifyTrace(trace)
      if (simplified) mergesMade = true
    }
    return mergesMade
  }

  private tryMergeTraces(trace1: SolvedTracePath, trace2: SolvedTracePath): boolean {
    const route1 = trace1.route!
    const route2 = trace2.route!
    const start1 = route1[0]
    const end1 = route1[route1.length - 1]
    const start2 = route2[0]
    const end2 = route2[route2.length - 1]

    const connections = [
      { dist: this.distance(end1, start2), reverse1: false, reverse2: false },
      { dist: this.distance(end1, end2), reverse1: false, reverse2: true },
      { dist: this.distance(start1, start2), reverse1: true, reverse2: false },
      { dist: this.distance(start1, end2), reverse1: true, reverse2: true },
    ]

    const closest = connections.reduce((min, conn) => conn.dist < min.dist ? conn : min)
    if (closest.dist > this.DISTANCE_THRESHOLD) return false

    if (closest.reverse1) route1.reverse()
    if (closest.reverse2) route2.reverse()
    trace1.route = [...route1, ...route2.slice(1)]
    return true
  }

  private simplifyTrace(trace: SolvedTracePath): boolean {
    const route = trace.route!
    if (route.length < 3) return false

    const simplified: Point[] = [route[0]]
    let simplified_count = 0

    for (let i = 1; i < route.length - 1; i++) {
      const prev = route[i - 1]
      const curr = route[i]
      const next = route[i + 1]
      if (!this.isCollinear(prev, curr, next)) {
        simplified.push(curr)
      } else {
        simplified_count++
      }
    }
    simplified.push(route[route.length - 1])
    if (simplified_count > 0) {
      trace.route = simplified
      return true
    }
    return false
  }

  private isCollinear(p1: Point, p2: Point, p3: Point): boolean {
    const v1 = { x: p2.x - p1.x, y: p2.y - p1.y }
    const v2 = { x: p3.x - p2.x, y: p3.y - p2.y }
    const len1 = Math.sqrt(v1.x * v1.x + v1.y * v1.y)
    const len2 = Math.sqrt(v2.x * v2.x + v2.y * v2.y)
    if (len1 < 0.001 || len2 < 0.001) return true
    v1.x /= len1; v1.y /= len1
    v2.x /= len2; v2.y /= len2
    const dotProduct = v1.x * v2.x + v1.y * v2.y
    const angle = Math.acos(Math.max(-1, Math.min(1, dotProduct)))
    return angle < this.COLLINEARITY_THRESHOLD
  }

  private distance(p1: Point, p2: Point): number {
    const dx = p2.x - p1.x; const dy = p2.y - p1.y
    return Math.sqrt(dx * dx + dy * dy)
  }

  getOutput(): CombineSegmentsSolverOutput {
    return { traces: this.traces }
  }
}
