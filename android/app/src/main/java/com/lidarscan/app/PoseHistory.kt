package com.lidarscan.app

import com.google.ar.core.Pose

/** Ring buffer of timestamped device poses with interpolation (GL thread only). */
class PoseHistory(private val cap: Int = 360) {
    private val t = LongArray(cap)
    private val p = arrayOfNulls<Pose>(cap)
    private var start = 0
    var size = 0; private set

    private fun idx(k: Int) = (start + k) % cap

    fun clear() { size = 0; start = 0 }

    fun add(time: Long, pose: Pose) {
        if (size > 0 && time <= t[idx(size - 1)]) return
        if (size == cap) { start = (start + 1) % cap; size-- }
        val i = idx(size)
        t[i] = time
        p[i] = pose
        size++
    }

    fun latestTime(): Long = if (size == 0) Long.MIN_VALUE else t[idx(size - 1)]
    fun oldestTime(): Long = if (size == 0) Long.MAX_VALUE else t[idx(0)]
    fun latest(): Pose? = if (size == 0) null else p[idx(size - 1)]

    /** Pose at [time], interpolated; null if outside the buffer or across a tracking gap. */
    fun at(time: Long): Pose? {
        if (size == 0 || time < oldestTime() || time > latestTime()) return null
        var lo = 0
        var hi = size - 1
        while (lo < hi) {
            val m = (lo + hi) ushr 1
            if (t[idx(m)] < time) lo = m + 1 else hi = m
        }
        val i1 = idx(lo)
        if (lo == 0 || t[i1] == time) return p[i1]
        val i0 = idx(lo - 1)
        val dt = t[i1] - t[i0]
        if (dt > 250_000_000L) return null
        return Pose.makeInterpolated(p[i0], p[i1], ((time - t[i0]).toDouble() / dt).toFloat())
    }
}
