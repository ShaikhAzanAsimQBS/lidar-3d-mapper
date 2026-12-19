package com.lidarscan.app

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.graphics.RectF
import android.util.AttributeSet
import android.view.View
import com.lidarscan.app.render.RingGeometry
import kotlin.math.min

/**
 * Top-down coverage dial, "heading up": you are always the white arrow at the bottom, the object
 * is in the middle. Outer ring = low viewpoints, middle = mid height, inner = high (above).
 * Sectors go red -> yellow -> green as new lidar surface is captured from that viewpoint.
 */
class CoverageView(ctx: Context, attrs: AttributeSet?) : View(ctx, attrs) {
    private var cells = IntArray(ScanEngine.AZ * ScanEngine.EL)
    private var target = 150f
    private var userPhiDeg: Float? = null
    private var userCell = -1
    private var hasCenter = false
    private var pct = 0

    private val arc = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeCap = Paint.Cap.BUTT }
    private val bg = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.argb(150, 0, 0, 0) }
    private val txt = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.WHITE; textAlign = Paint.Align.CENTER; isFakeBoldText = true }
    private val marker = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.WHITE; style = Paint.Style.FILL }
    private val outline = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.WHITE; style = Paint.Style.STROKE; strokeWidth = 3f }
    private val rect = RectF()
    private val path = Path()

    fun update(cells: IntArray, target: Float, userPhiDeg: Float?, userCell: Int, hasCenter: Boolean, pct: Int) {
        this.cells = cells; this.target = target; this.userPhiDeg = userPhiDeg
        this.userCell = userCell; this.hasCenter = hasCenter; this.pct = pct
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        val size = min(width, height).toFloat()
        val cx = width / 2f
        val cy = height / 2f
        val radius = size / 2f
        canvas.drawCircle(cx, cy, radius, bg)
        val rMax = radius * 0.86f
        if (!hasCenter) {
            txt.textSize = size * 0.11f
            canvas.drawText("tap ◎ Center", cx, cy, txt)
            canvas.drawText("then the object", cx, cy + size * 0.13f, txt)
            return
        }
        // rotate so that the user's own position is at the bottom (canvas angle 90)
        val rot = userPhiDeg?.let { 90f - it } ?: 0f
        val bands = arrayOf(floatArrayOf(0.74f, 1.0f), floatArrayOf(0.47f, 0.70f), floatArrayOf(0.20f, 0.43f))
        val step = 360f / ScanEngine.AZ
        for (tier in 0 until ScanEngine.EL) {
            val r0 = rMax * bands[tier][0]
            val r1 = rMax * bands[tier][1]
            val rm = (r0 + r1) / 2f
            arc.strokeWidth = r1 - r0
            rect.set(cx - rm, cy - rm, cx + rm, cy + rm)
            for (az in 0 until ScanEngine.AZ) {
                val idx = tier * ScanEngine.AZ + az
                val c = RingGeometry.ratioColor(min(1f, cells[idx] / target))
                arc.color = Color.argb(255, (c[0] * 255).toInt(), (c[1] * 255).toInt(), (c[2] * 255).toInt())
                arc.alpha = if (cells[idx] == 0) 110 else 255
                canvas.drawArc(rect, az * step + rot + 1f, step - 2f, false, arc)
                if (idx == userCell) {
                    outline.strokeWidth = 3f
                    val ro = r1 + 1f; val ri = r0 - 1f
                    rect.set(cx - ro, cy - ro, cx + ro, cy + ro)
                    canvas.drawArc(rect, az * step + rot, step, false, outline)
                    rect.set(cx - ri, cy - ri, cx + ri, cy + ri)
                    canvas.drawArc(rect, az * step + rot, step, false, outline)
                    rect.set(cx - rm, cy - rm, cx + rm, cy + rm)
                }
            }
        }
        // "you" arrow at the bottom, pointing at the object
        if (userPhiDeg != null) {
            val yb = cy + rMax + (radius - rMax) * 0.9f
            val yt = cy + rMax + (radius - rMax) * 0.1f
            val hw = (radius - rMax) * 0.7f
            path.reset()
            path.moveTo(cx, yt); path.lineTo(cx - hw, yb); path.lineTo(cx + hw, yb); path.close()
            canvas.drawPath(path, marker)
        }
        txt.textSize = size * 0.15f
        canvas.drawText("$pct%", cx, cy + size * 0.05f, txt)
    }
}
