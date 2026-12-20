package com.jmarsh.roommeasure

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.ImageFormat
import android.graphics.Rect
import android.graphics.YuvImage
import android.media.Image
import com.google.android.gms.tasks.Tasks
import com.google.mlkit.vision.common.InputImage
import com.google.mlkit.vision.label.ImageLabeling
import com.google.mlkit.vision.label.defaults.ImageLabelerOptions
import com.google.mlkit.vision.objects.ObjectDetection
import com.google.mlkit.vision.objects.defaults.ObjectDetectorOptions
import java.io.ByteArrayOutputStream
import java.util.concurrent.Executors
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min

/** Something the scanner recognised, in world (ARCore) coordinates, meters. */
class Found(
    val type: String,
    var label: String,
    var x: Float, var y: Float, var z: Float,
    var w: Float,            // estimated width, 0 = unknown
    var tall: Float,         // estimated height, 0 = unknown
    var facingX: Float, var facingZ: Float,  // unit vector from the object toward where the camera was
    var conf: Float,
    var count: Int = 1,
    var wsum: Float = 1f
)

/**
 * Snapshot of one camera frame, taken on the GL thread so the frame can be released right away.
 * Pixels are in the CPU image's sensor orientation.
 */
class Capture(
    val nv21: ByteArray,         // camera image, sensor orientation
    val sensorW: Int, val sensorH: Int, val rotation: Int,
    val fx: Float, val fy: Float, val cx: Float, val cy: Float,
    val pose: FloatArray,        // 4x4 column-major camera pose (camera -> world)
    val camX: Float, val camY: Float, val camZ: Float,
    val depth: ShortArray?, val depthW: Int, val depthH: Int, val depthRowShorts: Int,
    val floorY: Float?
)

/**
 * Runs Google's on-device ML Kit object detector and image labeler on camera snapshots and
 * keeps a de-duplicated list of the furniture and fixtures it has seen, placed in the room.
 */
class SceneDetector {
    private val exec = Executors.newSingleThreadExecutor()
    private val detector = ObjectDetection.getClient(
        ObjectDetectorOptions.Builder()
            .setDetectorMode(ObjectDetectorOptions.SINGLE_IMAGE_MODE)
            .enableMultipleObjects()
            .enableClassification()
            .build()
    )
    private val labeler = ImageLabeling.getClient(
        ImageLabelerOptions.Builder().setConfidenceThreshold(0.45f).build()
    )

    @Volatile var busy = false
        private set
    private val found = mutableListOf<Found>()

    fun snapshot(): List<Found> = synchronized(found) { found.map { it } }

    /** The things good enough to put on the floor plan. */
    fun confirmed(): List<Found> = synchronized(found) { found.filter { it.count >= 2 || it.conf >= 0.9f } }

    fun close() {
        exec.shutdown()
        try { detector.close() } catch (e: Exception) {}
        try { labeler.close() } catch (e: Exception) {}
    }

    fun submit(c: Capture) {
        if (busy) return
        busy = true
        exec.execute {
            try { analyse(c) } catch (e: Exception) { /* ignore a bad frame */ }
            finally { busy = false }
        }
    }

    // ------------------------------------------------------------------ analysis

    private fun analyse(c: Capture) {
        val bmp = nv21ToUprightBitmap(c.nv21, c.sensorW, c.sensorH, c.rotation) ?: return
        val img = InputImage.fromBitmap(bmp, 0)

        // 1) boxed objects (couch, TV, table, plant…), labelled by cropping and asking the labeler
        val objects = Tasks.await(detector.process(img))
        for (o in objects) {
            val box = Rect(o.boundingBox)
            if (!box.intersect(0, 0, bmp.width, bmp.height)) continue
            if (box.width() < 24 || box.height() < 24) continue
            var best: String? = null
            var bestLabel = ""
            var bestConf = 0f
            try {
                val crop = Bitmap.createBitmap(bmp, box.left, box.top, box.width(), box.height())
                val labels = Tasks.await(labeler.process(InputImage.fromBitmap(crop, 0)))
                for (l in labels) {
                    val t = mapLabel(l.text.lowercase()) ?: continue
                    if (l.confidence > bestConf) { best = t; bestLabel = l.text; bestConf = l.confidence }
                }
            } catch (e: Exception) {}
            if (best == null) {
                // fall back on the detector's own broad category
                for (l in o.labels) {
                    val txt = l.text.lowercase()
                    if ("plant" in txt) { best = "plant"; bestLabel = "Plant"; bestConf = l.confidence }
                }
            }
            val type = best ?: continue
            place(c, type, prettyName(type, bestLabel), bestConf, box)
        }

        // 2) whole-frame labels catch wall things the box detector usually misses (doors, windows, curtains, trees)
        val labels = Tasks.await(labeler.process(img))
        for (l in labels) {
            if (l.confidence < 0.66f) continue
            val t = mapLabel(l.text.lowercase()) ?: continue
            if (t != "door" && t != "window" && t != "curtain" && t != "xmastree") continue
            val w = bmp.width
            val h = bmp.height
            val box = Rect((w * 0.4f).toInt(), (h * 0.35f).toInt(), (w * 0.6f).toInt(), (h * 0.65f).toInt())
            place(c, t, prettyName(t, l.text), l.confidence * 0.9f, box, centreOnly = true)
        }
    }

    /** upright bitmap pixel -> sensor (CPU image) pixel */
    private fun toSensor(c: Capture, x: Float, y: Float): FloatArray = when (c.rotation) {
        90 -> floatArrayOf(y, c.sensorH - 1 - x)
        180 -> floatArrayOf(c.sensorW - 1 - x, c.sensorH - 1 - y)
        270 -> floatArrayOf(c.sensorW - 1 - y, x)
        else -> floatArrayOf(x, y)
    }

    private fun depthAt(c: Capture, u: Float, v: Float): Float? {
        val d = c.depth ?: return null
        val du = (u / c.sensorW * c.depthW).toInt()
        val dv = (v / c.sensorH * c.depthH).toInt()
        val vals = ArrayList<Int>()
        for (yy in dv - 2..dv + 2) for (xx in du - 2..du + 2) {
            if (xx < 0 || yy < 0 || xx >= c.depthW || yy >= c.depthH) continue
            val mm = d[yy * c.depthRowShorts + xx].toInt() and 0xFFFF
            if (mm in 200..8000) vals.add(mm)
        }
        if (vals.size < 3) return null
        vals.sort()
        return vals[vals.size / 2] / 1000f
    }

    private fun camToWorld(c: Capture, x: Float, y: Float, z: Float): FloatArray {
        val m = c.pose
        return floatArrayOf(
            m[0] * x + m[4] * y + m[8] * z + m[12],
            m[1] * x + m[5] * y + m[9] * z + m[13],
            m[2] * x + m[6] * y + m[10] * z + m[14]
        )
    }

    private fun place(c: Capture, type: String, label: String, conf: Float, box: Rect, centreOnly: Boolean = false) {
        // centre of the box -> 3D point using depth; otherwise bottom of the box -> floor
        val cs = toSensor(c, box.exactCenterX(), box.exactCenterY())
        var world: FloatArray? = null
        val d = depthAt(c, cs[0], cs[1])
        if (d != null) {
            world = camToWorld(c, (cs[0] - c.cx) / c.fx * d, -(cs[1] - c.cy) / c.fy * d, -d)
        } else if (!centreOnly && c.floorY != null) {
            val bs = toSensor(c, box.exactCenterX(), box.bottom.toFloat())
            val dirCam = floatArrayOf((bs[0] - c.cx) / c.fx, -(bs[1] - c.cy) / c.fy, -1f)
            val o = camToWorld(c, 0f, 0f, 0f)
            val p = camToWorld(c, dirCam[0], dirCam[1], dirCam[2])
            val dx = p[0] - o[0]; val dy = p[1] - o[1]; val dz = p[2] - o[2]
            if (dy < -0.02f) {
                val t = (c.floorY - o[1]) / dy
                if (t > 0f && t < 12f) world = floatArrayOf(o[0] + dx * t, c.floorY, o[2] + dz * t)
            }
        }
        val pw = world ?: return
        if (d != null) {
            // depth sees the front surface; move back to roughly the middle of the object
            val back = halfDepth(type)
            val hx = pw[0] - c.camX
            val hz = pw[2] - c.camZ
            val hl = hypot(hx, hz)
            if (hl > 0.2f && back > 0f) { pw[0] += hx / hl * back; pw[2] += hz / hl * back }
        }
        val dist = hypot(pw[0] - c.camX, pw[2] - c.camZ)
        if (dist > 5.5f || dist < 0.3f) return
        val wt = 1f / max(dist, 1f)   // close sightings count more

        // rough real size from the box and the distance
        var estW = 0f
        var estH = 0f
        if (d != null && !centreOnly) {
            estW = box.width() / c.fx * d
            estH = box.height() / c.fy * d
        }
        var t = type
        if (t == "dining" && estH > 0f && estH < 0.62f) t = "coffee"

        var fx = c.camX - pw[0]
        var fz = c.camZ - pw[2]
        val fl = hypot(fx, fz)
        if (fl > 1e-3f) { fx /= fl; fz /= fl } else { fx = 0f; fz = 1f }

        synchronized(found) {
            val near = found.firstOrNull { it.type == t && hypot(it.x - pw[0], it.z - pw[2]) < mergeRadius(t) }
            if (near != null) {
                val n = near.count.toFloat()
                val ws = near.wsum
                near.x = (near.x * ws + pw[0] * wt) / (ws + wt)
                near.y = (near.y * ws + pw[1] * wt) / (ws + wt)
                near.z = (near.z * ws + pw[2] * wt) / (ws + wt)
                near.wsum = ws + wt
                if (estW > 0f) near.w = if (near.w > 0f) (near.w * n + estW) / (n + 1) else estW
                if (estH > 0f) near.tall = if (near.tall > 0f) (near.tall * n + estH) / (n + 1) else estH
                near.conf = max(near.conf, conf)
                near.count++
                if (conf > 0.8f) near.label = label
            } else if (found.size < 40) {
                found.add(Found(t, label, pw[0], pw[1], pw[2], estW, estH, fx, fz, conf, 1, wt))
            }
        }
    }

    private fun halfDepth(t: String): Float = when (t) {
        "sofa", "armchair" -> 0.42f
        "bedq" -> 0.9f
        "dining" -> 0.4f
        "coffee" -> 0.28f
        "desk" -> 0.32f
        "dresser", "shelf" -> 0.2f
        "fridge" -> 0.35f
        "xmastree" -> 0.4f
        "plant", "lamp", "chair" -> 0.18f
        else -> 0f   // TVs, doors, windows, curtains are thin
    }

    private fun mergeRadius(t: String): Float = when (t) {
        "sofa", "bedq", "dining" -> 1.1f
        "door", "window", "curtain" -> 0.8f
        else -> 0.6f
    }

    companion object {
        fun mapLabel(s: String): String? = when {
            "christmas" in s -> "xmastree"
            "couch" in s || "sofa" in s || "loveseat" in s || "futon" in s -> "sofa"
            "television" in s || "monitor" in s || s == "tv" || "screen" in s || "display device" in s -> "tv65"
            "armchair" in s || "recliner" in s -> "armchair"
            "chair" in s || "stool" in s -> "chair"
            s == "bed" || "bed frame" in s || "mattress" in s || "bedroom" in s -> "bedq"
            "desk" in s -> "desk"
            "table" in s -> "dining"
            "shelf" in s || "bookcase" in s || "shelves" in s || "bookshelf" in s -> "shelf"
            "refrigerator" in s || "fridge" in s -> "fridge"
            "drawer" in s || "dresser" in s || "cabinet" in s || "cupboard" in s || "chest of drawers" in s -> "dresser"
            "curtain" in s || "drape" in s || "window blind" in s -> "curtain"
            "window" in s -> "window"
            "door" in s -> "door"
            "lamp" in s || "light fixture" in s || "chandelier" in s || "lighting" in s -> "lamp"
            "houseplant" in s || "flowerpot" in s || "plant" in s || "flower" in s || "tree" in s -> "plant"
            else -> null
        }

        fun prettyName(type: String, label: String): String = when (type) {
            "xmastree" -> "Christmas tree"
            "tv65" -> "TV"
            "bedq" -> "Bed"
            "dining" -> "Table"
            "coffee" -> "Coffee table"
            "sofa" -> "Couch"
            else -> label.replaceFirstChar { it.uppercase() }
        }

        /** Copy a camera YUV image into an NV21 byte array (fast; done before the frame is released). */
        fun yuvToNv21(img: Image): ByteArray {
            val w = img.width
            val h = img.height
            val nv21 = ByteArray(w * h * 3 / 2)
            val yPlane = img.planes[0]
            val yBuf = yPlane.buffer
            for (row in 0 until h) {
                val base = row * yPlane.rowStride
                for (col in 0 until w) nv21[row * w + col] = yBuf.get(base + col * yPlane.pixelStride)
            }
            val uPlane = img.planes[1]
            val vPlane = img.planes[2]
            val uBuf = uPlane.buffer
            val vBuf = vPlane.buffer
            var pos = w * h
            for (row in 0 until h / 2) {
                for (col in 0 until w / 2) {
                    nv21[pos++] = vBuf.get(row * vPlane.rowStride + col * vPlane.pixelStride)
                    nv21[pos++] = uBuf.get(row * uPlane.rowStride + col * uPlane.pixelStride)
                }
            }
            return nv21
        }

        /** NV21 -> upright ARGB bitmap. */
        fun nv21ToUprightBitmap(nv21: ByteArray, w: Int, h: Int, rotation: Int): Bitmap? {
            val out = ByteArrayOutputStream()
            YuvImage(nv21, ImageFormat.NV21, w, h, null).compressToJpeg(Rect(0, 0, w, h), 85, out)
            val bytes = out.toByteArray()
            val bmp = BitmapFactory.decodeByteArray(bytes, 0, bytes.size) ?: return null
            if (rotation == 0) return bmp
            val m = android.graphics.Matrix()
            m.postRotate(rotation.toFloat())
            return Bitmap.createBitmap(bmp, 0, 0, bmp.width, bmp.height, m, true)
        }
    }

    @Suppress("unused")
    private fun clamp(v: Float, lo: Float, hi: Float) = min(hi, max(lo, v))
    @Suppress("unused")
    private fun near(a: Float, b: Float) = abs(a - b) < 1e-3f
}
