package com.jmarsh.roommeasure

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/**
 * Panorama room scan: collects depth points while the user turns in place, then works out
 * the floor plan from the upper part of the walls (above the furniture), the ceiling height,
 * and any free-standing columns.
 */
class PanoMapper {

    class Column(val x: Float, val z: Float, val w: Float, val d: Float, val angle: Float)
    class Result(val outline: List<FloatArray>, val ceilingY: Float?, val columns: List<Column>)

    private val VOX = 0.05f
    private val vox = HashMap<Long, Int>()
    val spots = ArrayList<FloatArray>()          // where the user stood (x, z)
    val cover = Array(2) { BooleanArray(BINS) }  // [0] level turn, [1] tilted-up turn
    var frames = 0
        private set

    fun reset() {
        vox.clear(); spots.clear(); frames = 0
        for (b in cover) b.fill(false)
    }

    fun coverage(): Float {
        var n = 0
        for (b in cover) for (v in b) if (v) n++
        return n / (2f * BINS)
    }

    /** Mark which directions have been looked at, level and tilted up. */
    fun markView(dirX: Float, dirY: Float, dirZ: Float) {
        val yaw = atan2(dirX.toDouble(), (-dirZ).toDouble())
        val bin = (((yaw + PI) / (2 * PI)) * BINS).toInt().coerceIn(0, BINS - 1)
        if (dirY in -0.75f..0.08f) cover[0][bin] = true
        if (dirY > 0.12f && dirY < 0.85f) cover[1][bin] = true
    }

    fun addSpot(x: Float, z: Float) {
        for (s in spots) if (hypot(s[0] - x, s[1] - z) < 0.4f) return
        if (spots.size < 60) spots.add(floatArrayOf(x, z))
    }

    private fun key(ix: Int, iy: Int, iz: Int): Long =
        ((ix + OFF).toLong() shl 40) or ((iy + OFF).toLong() shl 20) or (iz + OFF).toLong()

    private fun kx(k: Long) = ((k shr 40) and MASK).toInt() - OFF
    private fun ky(k: Long) = ((k shr 20) and MASK).toInt() - OFF
    private fun kz(k: Long) = (k and MASK).toInt() - OFF

    /** Add one depth image (millimetres), with intrinsics scaled to the depth image and the camera pose (4x4, column-major). */
    fun addDepth(depth: ShortArray, dw: Int, dh: Int, rowShorts: Int, fx: Float, fy: Float, cx: Float, cy: Float, m: FloatArray) {
        frames++
        var v = 0
        while (v < dh) {
            var u = 0
            while (u < dw) {
                val mm = depth[v * rowShorts + u].toInt() and 0xFFFF
                if (mm in 300..6500) {
                    val d = mm / 1000f
                    val xc = (u - cx) / fx * d
                    val yc = -(v - cy) / fy * d
                    val zc = -d
                    val wx = m[0] * xc + m[4] * yc + m[8] * zc + m[12]
                    val wy = m[1] * xc + m[5] * yc + m[9] * zc + m[13]
                    val wz = m[2] * xc + m[6] * yc + m[10] * zc + m[14]
                    val k = key(floor(wx / VOX).toInt(), floor(wy / VOX).toInt(), floor(wz / VOX).toInt())
                    if (vox.size < 400000 || vox.containsKey(k)) vox[k] = (vox[k] ?: 0) + 1
                }
                u += 2
            }
            v += 2
        }
    }

    fun compute(floorY: Float): Result? {
        if (spots.isEmpty()) return null

        // 1) ceiling: the densest horizontal layer well above the floor
        val yHist = HashMap<Int, Int>()
        for ((k, c) in vox) {
            val y = (ky(k) + 0.5f) * VOX
            if (y > floorY + 1.9f && y < floorY + 4.5f) yHist[ky(k)] = (yHist[ky(k)] ?: 0) + c
        }
        var ceilY: Float? = null
        var bestC = 0
        for ((iy, c) in yHist) if (c > bestC) { bestC = c; ceilY = (iy + 0.5f) * VOX }
        if (bestC < 150) ceilY = null
        val ceil = ceilY ?: (floorY + 2.44f)

        // 2) wall band: above door tops when the ceiling allows, so open doorways don't leak
        var lo = if (ceil - floorY > 2.35f) floorY + 2.08f else floorY + 1.55f
        val hi = ceil - 0.1f
        if (hi - lo < 0.15f) lo = hi - 0.3f
        val p2 = HashMap<Long, Int>()
        for ((k, c) in vox) {
            val y = (ky(k) + 0.5f) * VOX
            if (y < lo || y > hi) continue
            val k2 = key(kx(k), 0, kz(k))
            p2[k2] = (p2[k2] ?: 0) + c
        }
        if (p2.size < 120) return null
        val px = FloatArray(p2.size)
        val pz = FloatArray(p2.size)
        val pw = FloatArray(p2.size)
        var n = 0
        for ((k, c) in p2) { px[n] = (kx(k) + 0.5f) * VOX; pz[n] = (kz(k) + 0.5f) * VOX; pw[n] = min(c, 6).toFloat(); n++ }

        // 3) main direction of the walls (rooms are mostly square-cornered)
        var bestT = 0.0
        var bestS = -1.0
        for (deg in 0 until 90) {
            val t = deg * PI / 180.0
            val s = score(px, pz, pw, n, t)
            if (s > bestS) { bestS = s; bestT = t }
        }
        for (step in -8..8) {               // refine to a quarter degree
            val t = bestT + step * 0.25 * PI / 180.0
            val s = score(px, pz, pw, n, t)
            if (s > bestS) { bestS = s; bestT = t }
        }
        val ct = cos(bestT).toFloat()
        val st = sin(bestT).toFloat()
        val toU = { x: Float, z: Float -> x * ct + z * st }
        val toW = { x: Float, z: Float -> -x * st + z * ct }

        // 4) candidate wall lines = peaks along each axis
        val us = FloatArray(n) { toU(px[it], pz[it]) }
        val ws = FloatArray(n) { toW(px[it], pz[it]) }
        val xs = peaks(us, pw, n)
        val zs = peaks(ws, pw, n)
        if (xs.size < 2 || zs.size < 2) return null

        // 5) what's open floor: cast rays from where the user stood until they hit a wall
        val G = 0.1f
        val minU = xs.first() - 1f
        val minW = zs.first() - 1f
        val gw = ((xs.last() + 1f - minU) / G).toInt() + 1
        val gh = ((zs.last() + 1f - minW) / G).toInt() + 1
        if (gw <= 0 || gh <= 0 || gw * gh > 4_000_000) return null
        val occ = IntArray(gw * gh)
        for (i in 0 until n) {
            val gi = ((us[i] - minU) / G).toInt(); val gj = ((ws[i] - minW) / G).toInt()
            if (gi in 0 until gw && gj in 0 until gh) occ[gj * gw + gi] += pw[i].toInt()
        }
        val wall = BooleanArray(gw * gh)
        for (j in 0 until gh) for (i in 0 until gw) {
            var s = 0
            for (dj in -1..1) for (di in -1..1) {
                val a = i + di; val b = j + dj
                if (a in 0 until gw && b in 0 until gh) s += occ[b * gw + a]
            }
            wall[j * gw + i] = occ[j * gw + i] >= 2 || s >= 6
        }
        val free = IntArray(gw * gh)
        val path = IntArray(200)
        for (sp in spots) {
            val su = toU(sp[0], sp[1]); val sw = toW(sp[0], sp[1])
            for (r in 0 until 720) {
                val a = r * PI / 360.0
                val du = cos(a).toFloat(); val dwv = sin(a).toFloat()
                var len = 0
                var t = 0.05f
                var hitWall = false
                while (t < 9f) {
                    val gi = ((su + du * t - minU) / G).toInt(); val gj = ((sw + dwv * t - minW) / G).toInt()
                    if (gi !in 0 until gw || gj !in 0 until gh) break
                    val idx = gj * gw + gi
                    if (wall[idx]) { hitWall = true; break }
                    if (len == 0 || path[len - 1] != idx) { if (len < path.size) path[len++] = idx }
                    t += 0.05f
                }
                if (hitWall) for (q in 0 until len) free[path[q]]++
            }
        }

        // 6) the room = the wall-line rectangles that are mostly open floor
        val nx = xs.size - 1
        val nz = zs.size - 1
        val inside = Array(nx) { BooleanArray(nz) }
        for (i in 0 until nx) for (j in 0 until nz) {
            var seen = 0; var tot = 0
            var u = xs[i] + 0.1f
            while (u < xs[i + 1] - 0.1f) {
                var w = zs[j] + 0.1f
                while (w < zs[j + 1] - 0.1f) {
                    val gi = ((u - minU) / G).toInt(); val gj = ((w - minW) / G).toInt()
                    if (gi in 0 until gw && gj in 0 until gh) { tot++; if (free[gj * gw + gi] > 0) seen++ }
                    w += G
                }
                u += G
            }
            inside[i][j] = tot > 0 && seen >= tot * 0.45f
        }
        // keep the part connected to where the user stood
        val s0 = spots[0]
        val si = xs.indexOfLast { it <= toU(s0[0], s0[1]) }.coerceIn(0, nx - 1)
        val sj = zs.indexOfLast { it <= toW(s0[0], s0[1]) }.coerceIn(0, nz - 1)
        if (!inside[si][sj]) {
            // stood near a line: use the largest region instead
        }
        val keep = Array(nx) { BooleanArray(nz) }
        run {
            var best: List<IntArray> = emptyList()
            val seen = Array(nx) { BooleanArray(nz) }
            for (i in 0 until nx) for (j in 0 until nz) {
                if (!inside[i][j] || seen[i][j]) continue
                val comp = ArrayList<IntArray>()
                val stack = ArrayDeque<IntArray>()
                stack.add(intArrayOf(i, j)); seen[i][j] = true
                var hasStart = false
                while (stack.isNotEmpty()) {
                    val c = stack.removeLast(); comp.add(c)
                    if (c[0] == si && c[1] == sj) hasStart = true
                    for ((di, dj) in listOf(1 to 0, -1 to 0, 0 to 1, 0 to -1)) {
                        val a = c[0] + di; val b = c[1] + dj
                        if (a in 0 until nx && b in 0 until nz && inside[a][b] && !seen[a][b]) { seen[a][b] = true; stack.add(intArrayOf(a, b)) }
                    }
                }
                if (hasStart) { best = comp; break }
                if (comp.size > best.size) best = comp
            }
            for (c in best) keep[c[0]][c[1]] = true
        }
        // fill enclosed holes; small ones are columns
        val outside = Array(nx) { BooleanArray(nz) }
        run {
            val stack = ArrayDeque<IntArray>()
            for (i in 0 until nx) for (j in 0 until nz) if ((i == 0 || j == 0 || i == nx - 1 || j == nz - 1) && !keep[i][j]) { outside[i][j] = true; stack.add(intArrayOf(i, j)) }
            while (stack.isNotEmpty()) {
                val c = stack.removeLast()
                for ((di, dj) in listOf(1 to 0, -1 to 0, 0 to 1, 0 to -1)) {
                    val a = c[0] + di; val b = c[1] + dj
                    if (a in 0 until nx && b in 0 until nz && !keep[a][b] && !outside[a][b]) { outside[a][b] = true; stack.add(intArrayOf(a, b)) }
                }
            }
        }
        val columns = ArrayList<Column>()
        val holeSeen = Array(nx) { BooleanArray(nz) }
        for (i in 0 until nx) for (j in 0 until nz) {
            if (keep[i][j] || outside[i][j] || holeSeen[i][j]) continue
            var i0 = i; var i1 = i; var j0 = j; var j1 = j
            val stack = ArrayDeque<IntArray>()
            stack.add(intArrayOf(i, j)); holeSeen[i][j] = true
            while (stack.isNotEmpty()) {
                val c = stack.removeLast()
                keep[c[0]][c[1]] = true
                i0 = min(i0, c[0]); i1 = max(i1, c[0]); j0 = min(j0, c[1]); j1 = max(j1, c[1])
                for ((di, dj) in listOf(1 to 0, -1 to 0, 0 to 1, 0 to -1)) {
                    val a = c[0] + di; val b = c[1] + dj
                    if (a in 0 until nx && b in 0 until nz && !keep[a][b] && !outside[a][b] && !holeSeen[a][b]) { holeSeen[a][b] = true; stack.add(intArrayOf(a, b)) }
                }
            }
            val cw = xs[i1 + 1] - xs[i0]; val cd = zs[j1 + 1] - zs[j0]
            if (cw < 1.5f && cd < 1.5f) {
                val cu = (xs[i0] + xs[i1 + 1]) / 2f; val cwv = (zs[j0] + zs[j1 + 1]) / 2f
                columns.add(Column(cu * ct - cwv * st, cu * st + cwv * ct, cw, cd, bestT.toFloat()))
            }
        }

        // 7) trace the outline of the kept rectangles
        val edges = HashMap<Long, MutableList<IntArray>>()   // start vertex -> list of end vertices
        fun vk(i: Int, j: Int): Long = (i.toLong() shl 32) or (j.toLong() and 0xffffffffL)
        fun ins(i: Int, j: Int) = i in 0 until nx && j in 0 until nz && keep[i][j]
        fun addEdge(a: Int, b: Int, c: Int, d: Int) { edges.getOrPut(vk(a, b)) { ArrayList() }.add(intArrayOf(c, d)) }
        var count = 0
        for (i in 0 until nx) for (j in 0 until nz) {
            if (!keep[i][j]) continue
            count++
            if (!ins(i, j - 1)) addEdge(i, j, i + 1, j)
            if (!ins(i + 1, j)) addEdge(i + 1, j, i + 1, j + 1)
            if (!ins(i, j + 1)) addEdge(i + 1, j + 1, i, j + 1)
            if (!ins(i - 1, j)) addEdge(i, j + 1, i, j)
        }
        if (count == 0 || edges.isEmpty()) return null
        var bestLoop: List<IntArray> = emptyList()
        while (edges.isNotEmpty()) {
            val startKey = edges.keys.first()
            val loop = ArrayList<IntArray>()
            var curK = startKey
            var guard = 0
            while (guard++ < 10000) {
                val list = edges[curK] ?: break
                val nxt = list.removeAt(list.size - 1)
                if (list.isEmpty()) edges.remove(curK)
                loop.add(intArrayOf((curK shr 32).toInt(), (curK and 0xffffffffL).toInt()))
                curK = vk(nxt[0], nxt[1])
                if (curK == startKey) break
            }
            if (loop.size > bestLoop.size) bestLoop = loop
        }
        // drop vertices in the middle of straight runs
        val simp = ArrayList<IntArray>()
        val L = bestLoop.size
        for (q in 0 until L) {
            val a = bestLoop[(q - 1 + L) % L]; val b = bestLoop[q]; val c = bestLoop[(q + 1) % L]
            val straight = (a[0] == b[0] && b[0] == c[0]) || (a[1] == b[1] && b[1] == c[1])
            if (!straight) simp.add(b)
        }
        if (simp.size < 3) return null
        val outline = simp.map { v ->
            val u = xs[v[0]]; val w = zs[v[1]]
            floatArrayOf(u * ct - w * st, floorY, u * st + w * ct)
        }
        return Result(outline, ceilY, columns)
    }

    private fun score(px: FloatArray, pz: FloatArray, pw: FloatArray, n: Int, t: Double): Double {
        val c = cos(t).toFloat(); val s = sin(t).toFloat()
        val hu = HashMap<Int, Float>(); val hw = HashMap<Int, Float>()
        for (i in 0 until n) {
            val u = px[i] * c + pz[i] * s
            val w = -px[i] * s + pz[i] * c
            val bu = floor(u / 0.05f).toInt(); val bw = floor(w / 0.05f).toInt()
            hu[bu] = (hu[bu] ?: 0f) + pw[i]
            hw[bw] = (hw[bw] ?: 0f) + pw[i]
        }
        var sc = 0.0
        for (v in hu.values) sc += (v * v).toDouble()
        for (v in hw.values) sc += (v * v).toDouble()
        return sc
    }

    /** Positions along one axis where many wall points line up. */
    private fun peaks(vals: FloatArray, wts: FloatArray, n: Int): List<Float> {
        var mn = Float.MAX_VALUE; var mx = -Float.MAX_VALUE
        for (i in 0 until n) { mn = min(mn, vals[i]); mx = max(mx, vals[i]) }
        val B = 0.05f
        val nb = ((mx - mn) / B).toInt() + 3
        if (nb <= 2 || nb > 20000) return emptyList()
        val h = FloatArray(nb)
        for (i in 0 until n) h[((vals[i] - mn) / B).toInt() + 1] += wts[i]
        val sm = FloatArray(nb)
        for (b in 1 until nb - 1) sm[b] = h[b - 1] + 2 * h[b] + h[b + 1]
        var top = 0f
        for (v in sm) top = max(top, v)
        var total = 0f
        for (v in h) total += v
        val thr = max(top * 0.12f, total * 0.015f)
        val cand = ArrayList<Pair<Float, Float>>()
        for (b in 1 until nb - 1) if (sm[b] >= thr && sm[b] >= sm[b - 1] && sm[b] > sm[b + 1]) cand.add((mn + (b - 1 + 0.5f) * B) to sm[b])
        // strongest first, no two closer than 30 cm
        cand.sortByDescending { it.second }
        val out = ArrayList<Float>()
        for ((p, _) in cand) if (out.none { abs(it - p) < 0.3f }) out.add(p)
        out.sort()
        return out
    }

    companion object {
        const val BINS = 24
        private const val OFF = 100000
        private const val MASK = 0xFFFFFL
    }
}
