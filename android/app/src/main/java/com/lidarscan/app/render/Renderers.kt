package com.lidarscan.app.render

import android.opengl.GLES11Ext
import android.opengl.GLES20.*
import com.google.ar.core.Coordinates2d
import com.google.ar.core.Frame
import com.lidarscan.app.ScanEngine
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import kotlin.math.cos
import kotlin.math.min
import kotlin.math.sin

object Gl {
    fun floatBuffer(n: Int): FloatBuffer =
        ByteBuffer.allocateDirect(n * 4).order(ByteOrder.nativeOrder()).asFloatBuffer()

    fun program(vs: String, fs: String): Int {
        val p = glCreateProgram()
        glAttachShader(p, compile(GL_VERTEX_SHADER, vs))
        glAttachShader(p, compile(GL_FRAGMENT_SHADER, fs))
        glLinkProgram(p)
        val st = IntArray(1)
        glGetProgramiv(p, GL_LINK_STATUS, st, 0)
        if (st[0] == 0) throw RuntimeException("link: " + glGetProgramInfoLog(p))
        return p
    }

    private fun compile(type: Int, src: String): Int {
        val s = glCreateShader(type)
        glShaderSource(s, src)
        glCompileShader(s)
        val st = IntArray(1)
        glGetShaderiv(s, GL_COMPILE_STATUS, st, 0)
        if (st[0] == 0) throw RuntimeException("shader: " + glGetShaderInfoLog(s))
        return s
    }
}

/** Draws the ARCore camera image as the background. */
class BackgroundRenderer {
    var textureId = -1; private set
    private var program = 0
    private var aPos = 0
    private var aTex = 0
    private var uTex = 0
    private val quad = Gl.floatBuffer(8).apply { put(floatArrayOf(-1f, -1f, 1f, -1f, -1f, 1f, 1f, 1f)); position(0) }
    private val quadTex = Gl.floatBuffer(8)

    fun create() {
        val t = IntArray(1)
        glGenTextures(1, t, 0)
        textureId = t[0]
        val target = GLES11Ext.GL_TEXTURE_EXTERNAL_OES
        glBindTexture(target, textureId)
        glTexParameteri(target, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE)
        glTexParameteri(target, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE)
        glTexParameteri(target, GL_TEXTURE_MIN_FILTER, GL_LINEAR)
        glTexParameteri(target, GL_TEXTURE_MAG_FILTER, GL_LINEAR)
        program = Gl.program(
            """
            attribute vec4 a_Pos; attribute vec2 a_Tex; varying vec2 v_Tex;
            void main() { gl_Position = a_Pos; v_Tex = a_Tex; }
            """.trimIndent(),
            """
            #extension GL_OES_EGL_image_external : require
            precision mediump float; varying vec2 v_Tex; uniform samplerExternalOES u_Tex;
            void main() { gl_FragColor = texture2D(u_Tex, v_Tex); }
            """.trimIndent()
        )
        aPos = glGetAttribLocation(program, "a_Pos")
        aTex = glGetAttribLocation(program, "a_Tex")
        uTex = glGetUniformLocation(program, "u_Tex")
    }

    fun update(frame: Frame) {
        if (frame.hasDisplayGeometryChanged()) {
            quad.position(0); quadTex.position(0)
            frame.transformCoordinates2d(
                Coordinates2d.OPENGL_NORMALIZED_DEVICE_COORDINATES, quad,
                Coordinates2d.TEXTURE_NORMALIZED, quadTex
            )
            quad.position(0); quadTex.position(0)
        }
    }

    fun draw(frame: Frame) {
        if (frame.timestamp == 0L) return
        glDisable(GL_DEPTH_TEST)
        glDepthMask(false)
        glUseProgram(program)
        glActiveTexture(GL_TEXTURE0)
        glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, textureId)
        glUniform1i(uTex, 0)
        quad.position(0); quadTex.position(0)
        glVertexAttribPointer(aPos, 2, GL_FLOAT, false, 0, quad)
        glVertexAttribPointer(aTex, 2, GL_FLOAT, false, 0, quadTex)
        glEnableVertexAttribArray(aPos)
        glEnableVertexAttribArray(aTex)
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4)
        glDisableVertexAttribArray(aPos)
        glDisableVertexAttribArray(aTex)
        glDepthMask(true)
        glEnable(GL_DEPTH_TEST)
    }
}

/** Coloured points / lines / triangles. The accumulated cloud lives in a growing VBO. */
class ColorRenderer {
    private var program = 0
    private var aPos = 0
    private var aColor = 0
    private var uMvp = 0
    private var uSize = 0
    private var vbo = 0
    private var capacity = 0
    private var uploaded = 0
    private var gen = -1
    private val staging = ByteBuffer.allocateDirect(16 * 16384).order(ByteOrder.nativeOrder())
    private val liveBuf = Gl.floatBuffer(3 * ScanEngine.LIVE_MAX)
    private val colorBuf = ByteBuffer.allocateDirect(4).order(ByteOrder.nativeOrder())

    fun create() {
        program = Gl.program(
            """
            uniform mat4 u_Mvp; uniform float u_Size;
            attribute vec3 a_Pos; attribute vec4 a_Color; varying vec4 v_Color;
            void main() { gl_Position = u_Mvp * vec4(a_Pos, 1.0); gl_PointSize = u_Size; v_Color = a_Color; }
            """.trimIndent(),
            """
            precision mediump float; varying vec4 v_Color;
            void main() { gl_FragColor = v_Color; }
            """.trimIndent()
        )
        aPos = glGetAttribLocation(program, "a_Pos")
        aColor = glGetAttribLocation(program, "a_Color")
        uMvp = glGetUniformLocation(program, "u_Mvp")
        uSize = glGetUniformLocation(program, "u_Size")
        val b = IntArray(1)
        glGenBuffers(1, b, 0)
        vbo = b[0]
        capacity = 0; uploaded = 0; gen = -1
    }

    /** Upload the voxel points added since last frame. */
    fun syncCloud(e: ScanEngine) {
        if (e.generation != gen) { gen = e.generation; uploaded = 0 }
        val n = e.dispCount
        glBindBuffer(GL_ARRAY_BUFFER, vbo)
        if (n > capacity) {
            capacity = maxOf(262_144, n * 2)
            glBufferData(GL_ARRAY_BUFFER, capacity * 16, null, GL_DYNAMIC_DRAW)
            uploaded = 0
        }
        val xyz = e.dispXYZ
        val rgb = e.dispRGB
        while (uploaded < n) {
            val chunk = min(16384, n - uploaded)
            staging.clear()
            for (i in uploaded until uploaded + chunk) {
                staging.putFloat(xyz[i * 3]).putFloat(xyz[i * 3 + 1]).putFloat(xyz[i * 3 + 2])
                val c = rgb[i]
                staging.put((c shr 16).toByte()).put((c shr 8).toByte()).put(c.toByte()).put(0xFF.toByte())
            }
            staging.flip()
            glBufferSubData(GL_ARRAY_BUFFER, uploaded * 16, chunk * 16, staging)
            uploaded += chunk
        }
        // colours filled in later (points first seen outside the camera view)
        val dirty = e.dirtyDisp
        for (k in 0 until dirty.size) {
            val i = dirty[k]
            if (i >= uploaded) continue
            val c = rgb[i]
            colorBuf.clear()
            colorBuf.put((c shr 16).toByte()).put((c shr 8).toByte()).put(c.toByte()).put(0xFF.toByte())
            colorBuf.flip()
            glBufferSubData(GL_ARRAY_BUFFER, i * 16 + 12, 4, colorBuf)
        }
        dirty.clear()
        glBindBuffer(GL_ARRAY_BUFFER, 0)
    }

    private fun begin(mvp: FloatArray, size: Float) {
        glUseProgram(program)
        glUniformMatrix4fv(uMvp, 1, false, mvp, 0)
        glUniform1f(uSize, size)
    }

    fun drawCloud(mvp: FloatArray, size: Float, count: Int) {
        if (count <= 0) return
        begin(mvp, size)
        glBindBuffer(GL_ARRAY_BUFFER, vbo)
        glVertexAttribPointer(aPos, 3, GL_FLOAT, false, 16, 0)
        glVertexAttribPointer(aColor, 4, GL_UNSIGNED_BYTE, true, 16, 12)
        glEnableVertexAttribArray(aPos)
        glEnableVertexAttribArray(aColor)
        glDrawArrays(GL_POINTS, 0, min(count, uploaded))
        glDisableVertexAttribArray(aPos)
        glDisableVertexAttribArray(aColor)
        glBindBuffer(GL_ARRAY_BUFFER, 0)
    }

    fun drawLive(mvp: FloatArray, pts: FloatArray, count: Int, size: Float) {
        if (count <= 0) return
        liveBuf.clear()
        liveBuf.put(pts, 0, count * 3)
        liveBuf.position(0)
        draw(GL_POINTS, mvp, liveBuf, null, count, size, floatArrayOf(1f, 0.2f, 0.85f, 1f))
    }

    fun draw(mode: Int, mvp: FloatArray, pos: FloatBuffer, col: FloatBuffer?, count: Int, size: Float = 1f,
             constColor: FloatArray = floatArrayOf(1f, 1f, 1f, 1f)) {
        if (count <= 0) return
        begin(mvp, size)
        glBindBuffer(GL_ARRAY_BUFFER, 0)
        pos.position(0)
        glVertexAttribPointer(aPos, 3, GL_FLOAT, false, 0, pos)
        glEnableVertexAttribArray(aPos)
        if (col != null) {
            col.position(0)
            glVertexAttribPointer(aColor, 4, GL_FLOAT, false, 0, col)
            glEnableVertexAttribArray(aColor)
        } else {
            glDisableVertexAttribArray(aColor)
            glVertexAttrib4f(aColor, constColor[0], constColor[1], constColor[2], constColor[3])
        }
        glDrawArrays(mode, 0, count)
        glDisableVertexAttribArray(aPos)
        glDisableVertexAttribArray(aColor)
    }
}

/** Coverage ring on the floor around the object center + a marker at the center. */
class RingGeometry {
    private val segs = 4
    private val maxVerts = ScanEngine.EL * ScanEngine.AZ * segs * 6
    val pos = Gl.floatBuffer(maxVerts * 3)
    val col = Gl.floatBuffer(maxVerts * 4)
    var count = 0; private set
    val linePos = Gl.floatBuffer(6 * 3)
    val lineCount = 6

    // tier 0 (low) outermost
    private val bands = arrayOf(floatArrayOf(0.94f, 1.04f), floatArrayOf(0.82f, 0.92f), floatArrayOf(0.70f, 0.80f))

    fun build(cells: IntArray, target: Float, c: FloatArray, ringY: Float, radius: Float) {
        pos.clear(); col.clear(); count = 0
        val step = 360f / ScanEngine.AZ
        for (tier in 0 until ScanEngine.EL) {
            val r0 = radius * bands[tier][0]
            val r1 = radius * bands[tier][1]
            for (az in 0 until ScanEngine.AZ) {
                val f = min(1f, cells[tier * ScanEngine.AZ + az] / target)
                val rgba = ratioColor(f)
                val a0 = az * step + 0.8f
                val a1 = (az + 1) * step - 0.8f
                for (k in 0 until segs) {
                    val t0 = Math.toRadians((a0 + (a1 - a0) * k / segs).toDouble())
                    val t1 = Math.toRadians((a0 + (a1 - a0) * (k + 1) / segs).toDouble())
                    val c0 = cos(t0).toFloat(); val s0 = sin(t0).toFloat()
                    val c1 = cos(t1).toFloat(); val s1 = sin(t1).toFloat()
                    vtx(c[0] + c0 * r0, ringY, c[2] + s0 * r0, rgba)
                    vtx(c[0] + c0 * r1, ringY, c[2] + s0 * r1, rgba)
                    vtx(c[0] + c1 * r1, ringY, c[2] + s1 * r1, rgba)
                    vtx(c[0] + c0 * r0, ringY, c[2] + s0 * r0, rgba)
                    vtx(c[0] + c1 * r1, ringY, c[2] + s1 * r1, rgba)
                    vtx(c[0] + c1 * r0, ringY, c[2] + s1 * r0, rgba)
                }
            }
        }
        pos.position(0); col.position(0)
        val m = radius * 0.08f
        linePos.clear()
        linePos.put(floatArrayOf(
            c[0], ringY, c[2], c[0], c[1], c[2],
            c[0] - m, c[1], c[2], c[0] + m, c[1], c[2],
            c[0], c[1], c[2] - m, c[0], c[1], c[2] + m,
        ))
        linePos.position(0)
    }

    private fun vtx(x: Float, y: Float, z: Float, rgba: FloatArray) {
        pos.put(x).put(y).put(z)
        col.put(rgba)
        count++
    }

    companion object {
        /** red (0) -> yellow (0.5) -> green (1) */
        fun ratioColor(f: Float): FloatArray {
            val a = if (f <= 0f) 0.30f else 0.60f
            return if (f < 0.5f) {
                val t = f / 0.5f
                floatArrayOf(1f, 0.15f + 0.70f * t, 0.10f, a)
            } else {
                val t = (f - 0.5f) / 0.5f
                floatArrayOf(1f - 0.85f * t, 0.85f + 0.10f * t, 0.10f + 0.25f * t, a)
            }
        }
    }
}
