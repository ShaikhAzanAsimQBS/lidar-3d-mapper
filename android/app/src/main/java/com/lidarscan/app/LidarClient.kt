package com.lidarscan.app

import java.io.BufferedInputStream
import java.io.DataInputStream
import java.io.IOException
import java.net.InetSocketAddress
import java.net.Socket
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.concurrent.ConcurrentLinkedQueue

/** One lidar revolution, timestamps already converted to this phone's System.nanoTime() base. */
class LidarScan(
    val tStartNs: Long,
    val tEndNs: Long,
    val n: Int,
    val angleDeg: FloatArray,
    val distM: FloatArray,
    val quality: ByteArray,
)

/**
 * TCP client for bridge/lidar_bridge.py. Keeps reconnecting, and keeps a clock offset to the
 * laptop with NTP-style ping/pong (the sample with the smallest round trip wins).
 */
class LidarClient(private val settings: ScanSettings) : LidarSource {

    companion object {
        private const val T_SCAN = 1
        private const val T_PONG = 2
        private const val T_INFO = 3
        private const val T_PING = 0x10
    }

    override val queue = ConcurrentLinkedQueue<LidarScan>()
    override val name = "Wi-Fi bridge"
    @Volatile override var lastScanNs = 0L; private set

    @Volatile override var connected = false; private set
    @Volatile override var synced = false; private set
    @Volatile override var info = ""; private set
    @Volatile override var scanHz = 0f; private set
    @Volatile override var rttMs = 0f; private set
    @Volatile override var lastError = ""; private set

    @Volatile private var offsetNs = 0L
    private val syncSamples = ArrayDeque<LongArray>()

    @Volatile private var running = false
    @Volatile private var socket: Socket? = null
    private var thread: Thread? = null
    private val writeLock = Any()

    override fun start() {
        if (running) return
        running = true
        thread = Thread({ runLoop() }, "lidar-client").apply { isDaemon = true; start() }
    }

    override fun stop() {
        running = false
        closeSocket()
        thread?.interrupt()
        thread = null
    }

    /** Drop the connection; the loop reconnects using the current settings. */
    fun reconnect() = closeSocket()

    private fun closeSocket() {
        try { socket?.close() } catch (_: Exception) { }
    }

    private fun runLoop() {
        while (running) {
            try {
                val s = Socket()
                s.tcpNoDelay = true
                s.connect(InetSocketAddress(settings.host, settings.port), 2000)
                s.soTimeout = 4000
                socket = s
                synchronized(syncSamples) { syncSamples.clear() }
                synced = false
                connected = true
                lastError = ""
                Thread({ pingLoop(s) }, "lidar-ping").apply { isDaemon = true; start() }
                readLoop(DataInputStream(BufferedInputStream(s.getInputStream(), 1 shl 16)))
            } catch (e: Exception) {
                lastError = e.javaClass.simpleName + ": " + (e.message ?: "")
            }
            connected = false
            synced = false
            scanHz = 0f
            closeSocket()
            socket = null
            if (running) try { Thread.sleep(1000) } catch (_: InterruptedException) { }
        }
    }

    private fun pingLoop(s: Socket) {
        val out = s.getOutputStream()
        val bb = ByteBuffer.allocate(13).order(ByteOrder.LITTLE_ENDIAN)
        try {
            while (running && !s.isClosed) {
                synchronized(writeLock) {
                    bb.clear()
                    bb.putInt(9)
                    bb.put(T_PING.toByte())
                    bb.putLong(System.nanoTime())
                    out.write(bb.array(), 0, 13)
                    out.flush()
                }
                Thread.sleep(if (synced) 400 else 50)
            }
        } catch (_: Exception) { }
    }

    private fun readLoop(inp: DataInputStream) {
        val hdr = ByteArray(5)
        var buf = ByteArray(8192)
        var hzCount = 0
        var hzT0 = System.nanoTime()
        while (running) {
            inp.readFully(hdr)
            val len = (hdr[0].toInt() and 0xff) or ((hdr[1].toInt() and 0xff) shl 8) or
                ((hdr[2].toInt() and 0xff) shl 16) or ((hdr[3].toInt() and 0xff) shl 24)
            val type = hdr[4].toInt() and 0xff
            val plen = len - 1
            if (plen < 0 || plen > (1 shl 20)) throw IOException("bad frame length $len")
            if (buf.size < plen) buf = ByteArray(plen)
            inp.readFully(buf, 0, plen)
            val bb = ByteBuffer.wrap(buf, 0, plen).order(ByteOrder.LITTLE_ENDIAN)
            when (type) {
                T_SCAN -> {
                    val t0 = bb.long
                    val t1 = bb.long
                    val n = bb.short.toInt() and 0xffff
                    val ang = FloatArray(n)
                    val dist = FloatArray(n)
                    val q = ByteArray(n)
                    for (i in 0 until n) {
                        ang[i] = (bb.short.toInt() and 0xffff) / 64f
                        dist[i] = (bb.short.toInt() and 0xffff) / 4000f   // q2 mm -> m
                        q[i] = bb.get()
                    }
                    if (synced) {
                        val off = offsetNs
                        queue.add(LidarScan(t0 - off, t1 - off, n, ang, dist, q))
                        while (queue.size > 64) queue.poll()
                    }
                    hzCount++
                    lastScanNs = System.nanoTime()
                    val now = System.nanoTime()
                    if (now - hzT0 > 1_000_000_000L) {
                        scanHz = hzCount * 1e9f / (now - hzT0)
                        hzCount = 0
                        hzT0 = now
                    }
                }
                T_PONG -> {
                    val tRecv = System.nanoTime()
                    val tSend = bb.long
                    val tBridge = bb.long
                    val rtt = tRecv - tSend
                    val off = tBridge - (tSend + tRecv) / 2
                    synchronized(syncSamples) {
                        syncSamples.addLast(longArrayOf(rtt, off))
                        while (syncSamples.size > 40) syncSamples.removeFirst()
                        val best = syncSamples.minBy { it[0] }
                        offsetNs = best[1]
                        rttMs = best[0] / 1e6f
                        if (syncSamples.size >= 5) synced = true
                    }
                }
                T_INFO -> info = String(buf, 0, plen, Charsets.UTF_8)
            }
        }
    }
}
