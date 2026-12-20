package com.jmarsh.roommeasure

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.DashPathEffect
import android.graphics.Paint
import android.graphics.RectF
import android.graphics.Typeface
import android.view.View

/** One thing to draw on top of the camera image, already in screen pixels. */
class DrawItem(
    val kind: Int,          // LINE, DOT, LABEL, RING
    val x1: Float, val y1: Float,
    val x2: Float = 0f, val y2: Float = 0f,
    val color: Int = Color.WHITE,
    val text: String? = null,
    val dashed: Boolean = false,
    val r: Float = 0f       // ARC radius
) {
    companion object {
        const val LINE = 0
        const val DOT = 1
        const val LABEL = 2
        const val RING = 3
        const val TAG = 4      // see-through label: outlined text, no filled background
        const val ARC = 5      // ring segment: x1,y1 centre, x2 start angle, y2 sweep, r radius
        const val BOX = 6      // filled rectangle x1,y1 - x2,y2
    }
}

/** Draws measurement lines, points, labels and the crosshair over the camera view. */
class Overlay(context: Context) : View(context) {

    @Volatile var items: List<DrawItem> = emptyList()
    @Volatile var locked: Boolean = false   // crosshair is on a detected surface

    private val d = resources.displayMetrics.density
    private val line = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeCap = Paint.Cap.ROUND; strokeWidth = 4f * d }
    private val shadow = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeCap = Paint.Cap.ROUND; strokeWidth = 7f * d; color = 0x66000000 }
    private val dash = DashPathEffect(floatArrayOf(10f * d, 8f * d), 0f)
    private val fill = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val text = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.WHITE; textSize = 15f * d; typeface = Typeface.DEFAULT_BOLD; textAlign = Paint.Align.CENTER
    }
    private val ring = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 2.5f * d }
    private val rect = RectF()
    private val arcPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 9f * resources.displayMetrics.density; strokeCap = Paint.Cap.BUTT }
    private val tagText = Paint(Paint.ANTI_ALIAS_FLAG).apply { typeface = Typeface.DEFAULT_BOLD; textAlign = Paint.Align.CENTER }
    private val tagStroke = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        typeface = Typeface.DEFAULT_BOLD; textAlign = Paint.Align.CENTER; color = 0xAA000000.toInt()
        style = Paint.Style.STROKE; strokeWidth = 3f * resources.displayMetrics.density; textSize = 13f * resources.displayMetrics.density
    }
    private val tagBox = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 1.5f * resources.displayMetrics.density }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val list = items
        for (it in list) {
            when (it.kind) {
                DrawItem.LINE -> {
                    shadow.pathEffect = if (it.dashed) dash else null
                    line.pathEffect = if (it.dashed) dash else null
                    line.color = it.color
                    canvas.drawLine(it.x1, it.y1, it.x2, it.y2, shadow)
                    canvas.drawLine(it.x1, it.y1, it.x2, it.y2, line)
                }
                DrawItem.DOT -> {
                    fill.color = Color.WHITE
                    canvas.drawCircle(it.x1, it.y1, 7f * d, fill)
                    fill.color = it.color
                    canvas.drawCircle(it.x1, it.y1, 5f * d, fill)
                }
                DrawItem.RING -> {
                    ring.color = it.color
                    canvas.drawCircle(it.x1, it.y1, 9f * d, ring)
                }
                DrawItem.BOX -> {
                    fill.color = it.color
                    canvas.drawRect(it.x1, it.y1, it.x2, it.y2, fill)
                }
                DrawItem.ARC -> {
                    arcPaint.color = it.color
                    rect.set(it.x1 - it.r, it.y1 - it.r, it.x1 + it.r, it.y1 + it.r)
                    canvas.drawArc(rect, it.x2, it.y2, false, arcPaint)
                }
                DrawItem.TAG -> {
                    val t = it.text ?: continue
                    tagText.textSize = 13f * d
                    val w = tagText.measureText(t) + 16f * d
                    val h = 24f * d
                    rect.set(it.x1 - w / 2, it.y1 - h / 2, it.x1 + w / 2, it.y1 + h / 2)
                    tagBox.color = it.color
                    canvas.drawRoundRect(rect, h / 2, h / 2, tagBox)
                    canvas.drawText(t, it.x1, it.y1 + 4.5f * d, tagStroke)
                    tagText.color = Color.WHITE
                    canvas.drawText(t, it.x1, it.y1 + 4.5f * d, tagText)
                    // thin leader line down to the object
                    canvas.drawLine(it.x1, it.y1 + h / 2, it.x1, it.y1 + h / 2 + 8f * d, tagBox)
                }
                DrawItem.LABEL -> {
                    val t = it.text ?: continue
                    val w = text.measureText(t) + 20f * d
                    val h = 30f * d
                    rect.set(it.x1 - w / 2, it.y1 - h / 2, it.x1 + w / 2, it.y1 + h / 2)
                    fill.color = it.color
                    canvas.drawRoundRect(rect, h / 2, h / 2, fill)
                    canvas.drawText(t, it.x1, it.y1 + 5.5f * d, text)
                }
            }
        }
        // crosshair
        val cx = width / 2f
        val cy = height / 2f
        ring.color = if (locked) 0xFF6CC49A.toInt() else Color.WHITE
        ring.strokeWidth = 3f * d
        canvas.drawCircle(cx, cy, 22f * d, ring)
        ring.strokeWidth = 2.5f * d
        fill.color = ring.color
        canvas.drawCircle(cx, cy, 3f * d, fill)
    }
}
