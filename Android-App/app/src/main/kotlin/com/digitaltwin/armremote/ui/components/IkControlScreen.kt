package com.digitaltwin.armremote.ui.components

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.Slider
import androidx.compose.material3.SliderDefaults
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.digitaltwin.armremote.protocol.IkBranch
import com.digitaltwin.armremote.protocol.PitchMode
import com.digitaltwin.armremote.protocol.RobotStateSnapshot
import com.digitaltwin.armremote.protocol.Vec3Mm
import com.digitaltwin.armremote.ui.theme.AccentBlue
import com.digitaltwin.armremote.ui.theme.AccentBlueBorder
import com.digitaltwin.armremote.ui.theme.AccentBlueSoft
import com.digitaltwin.armremote.ui.theme.AccentBlueText
import com.digitaltwin.armremote.ui.theme.AxisX
import com.digitaltwin.armremote.ui.theme.AxisY
import com.digitaltwin.armremote.ui.theme.AxisZ
import com.digitaltwin.armremote.ui.theme.BgApp
import com.digitaltwin.armremote.ui.theme.BgRaised
import com.digitaltwin.armremote.ui.theme.BgSurface
import com.digitaltwin.armremote.ui.theme.BorderHairline
import com.digitaltwin.armremote.ui.theme.EStopRed
import com.digitaltwin.armremote.ui.theme.StatusErrSoft
import com.digitaltwin.armremote.ui.theme.StatusErrText
import com.digitaltwin.armremote.ui.theme.StatusOk
import com.digitaltwin.armremote.ui.theme.StatusOkSoft
import com.digitaltwin.armremote.ui.theme.StatusOkText
import com.digitaltwin.armremote.ui.theme.StatusWarnSoft
import com.digitaltwin.armremote.ui.theme.StatusWarnText
import com.digitaltwin.armremote.ui.theme.TabularReadoutMedium
import com.digitaltwin.armremote.ui.theme.TabularReadoutSmall
import com.digitaltwin.armremote.ui.theme.TextMuted
import com.digitaltwin.armremote.ui.theme.TextPrimary
import com.digitaltwin.armremote.ui.theme.TextSecondary
import java.util.Locale

private const val XY_RANGE_MM = 400f

@Composable
fun IkControlScreen(
    robotState: RobotStateSnapshot,
    stepMm: Float,
    onStepMmChange: (Float) -> Unit,
    onTargetChange: (Vec3Mm, Boolean) -> Unit,
    onNudge: (Float, Float, Float) -> Unit,
    onSyncToTcp: () -> Unit,
    onPitchChange: (PitchMode, Float) -> Unit,
    onBranchChange: (IkBranch) -> Unit,
    modifier: Modifier = Modifier,
) {
    val haptic = LocalHapticFeedback.current
    val target = robotState.ik.targetMm
    val currentTarget by rememberUpdatedState(target)
    val status = robotState.ik.status

    Column(
        modifier = modifier
            .fillMaxSize()
            .background(BgApp)
            .verticalScroll(rememberScrollState()),
    ) {
        // Live TCP & Solver Status Strip
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .background(BgSurface)
                .padding(horizontal = 12.dp, vertical = 10.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            AxisBadgeReadout("X", AxisX, target.x, Modifier.weight(1f))
            AxisBadgeReadout("Y", AxisY, target.y, Modifier.weight(1f))
            AxisBadgeReadout("Z", AxisZ, target.z, Modifier.weight(1f))
            Surface(
                modifier = Modifier
                    .defaultMinSize(minWidth = 56.dp, minHeight = 48.dp)
                    .clickable {
                        haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                        onSyncToTcp()
                    },
                color = BgRaised,
                shape = RoundedCornerShape(6.dp),
                border = BorderStroke(1.dp, BorderHairline),
            ) {
                Box(
                    modifier = Modifier.padding(horizontal = 10.dp),
                    contentAlignment = Alignment.Center,
                ) {
                    Text(
                        text = "Sync",
                        fontSize = 12.sp,
                        fontWeight = FontWeight.Medium,
                        color = TextPrimary,
                    )
                }
            }
        }

        // Solver status hairline bar
        val (statusText, statusBg, statusFg) = when (status) {
            "reached" -> Triple(
                "REACHED · ${String.format(Locale.US, "%.1f mm", robotState.ik.errorMm ?: 0f)}",
                StatusOkSoft,
                StatusOkText,
            )
            "limit_clamped" -> Triple(
                "LIMIT CLAMPED · ${String.format(Locale.US, "%.1f mm", robotState.ik.errorMm ?: 0f)}",
                StatusWarnSoft,
                StatusWarnText,
            )
            "unreachable", "jump_blocked" -> Triple(
                status.replace('_', ' ').uppercase(Locale.US),
                StatusErrSoft,
                StatusErrText,
            )
            else -> Triple("READY · ${robotState.ik.solver.uppercase(Locale.US)}", BgSurface, TextMuted)
        }
        Box(
            modifier = Modifier
                .fillMaxWidth()
                .background(statusBg)
                .padding(horizontal = 16.dp, vertical = 6.dp),
        ) {
            Text(
                text = statusText,
                style = TabularReadoutSmall.copy(
                    fontWeight = FontWeight.SemiBold,
                    color = statusFg,
                ),
            )
        }
        HorizontalDivider(thickness = 1.dp, color = BorderHairline)

        // Spatial control: XY Planar Jog Pad + Z Elevation Track
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 16.dp, vertical = 12.dp),
            horizontalArrangement = Arrangement.spacedBy(12.dp),
        ) {
            XyJogPad(
                target = target,
                onDragTarget = { next -> onTargetChange(next, false) },
                onDragEnd = { next -> onTargetChange(next, true) },
                modifier = Modifier
                    .weight(1f)
                    .height(220.dp),
            )
            ZElevationTrack(
                target = target,
                onDragTarget = { next -> onTargetChange(next, false) },
                onDragEnd = { next -> onTargetChange(next, true) },
                modifier = Modifier
                    .width(72.dp)
                    .height(220.dp),
            )
        }

        HorizontalDivider(thickness = 1.dp, color = BorderHairline)

        // XY Axis Sliders
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 16.dp, vertical = 12.dp),
            verticalArrangement = Arrangement.spacedBy(4.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    text = "XY SLIDERS",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.Medium,
                    color = TextMuted,
                    letterSpacing = 0.5.sp,
                )
                Text(
                    text = "-400 … +400 mm",
                    style = TabularReadoutSmall.copy(color = TextMuted),
                )
            }
            AxisSliderRow(
                axis = "X",
                color = AxisX,
                valueMm = target.x,
                valueRange = -XY_RANGE_MM..XY_RANGE_MM,
                onValueChange = { nextX -> onTargetChange(currentTarget.copy(x = nextX), false) },
                onValueChangeFinished = { finalX -> onTargetChange(currentTarget.copy(x = finalX), true) },
            )
            AxisSliderRow(
                axis = "Y",
                color = AxisY,
                valueMm = target.y,
                valueRange = -XY_RANGE_MM..XY_RANGE_MM,
                onValueChange = { nextY -> onTargetChange(currentTarget.copy(y = nextY), false) },
                onValueChangeFinished = { finalY -> onTargetChange(currentTarget.copy(y = finalY), true) },
            )
        }

        HorizontalDivider(thickness = 1.dp, color = BorderHairline)

        // Precision Stepper Matrix
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 16.dp, vertical = 12.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Text(
                    text = "STEP",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.Medium,
                    color = TextMuted,
                    letterSpacing = 0.5.sp,
                )
                Spacer(Modifier.weight(1f))
                listOf(1f, 5f, 10f, 25f).forEach { s ->
                    val selected = stepMm == s
                    Surface(
                        modifier = Modifier
                            .defaultMinSize(minWidth = 48.dp, minHeight = 48.dp)
                            .clickable { onStepMmChange(s) },
                        color = if (selected) AccentBlueSoft else BgRaised,
                        shape = RoundedCornerShape(6.dp),
                        border = BorderStroke(1.dp, if (selected) AccentBlueBorder else BorderHairline),
                    ) {
                        Box(
                            modifier = Modifier.padding(horizontal = 8.dp),
                            contentAlignment = Alignment.Center,
                        ) {
                            Text(
                                text = "${s.toInt()}",
                                style = TabularReadoutSmall.copy(
                                    fontSize = 12.sp,
                                    color = if (selected) AccentBlueText else TextSecondary,
                                ),
                            )
                        }
                    }
                }
            }

            AxisStepperRow(
                axis = "X",
                color = AxisX,
                valueMm = target.x,
                stepMm = stepMm,
                onMinus = { onNudge(-stepMm, 0f, 0f) },
                onPlus = { onNudge(stepMm, 0f, 0f) },
            )
            AxisStepperRow(
                axis = "Y",
                color = AxisY,
                valueMm = target.y,
                stepMm = stepMm,
                onMinus = { onNudge(0f, -stepMm, 0f) },
                onPlus = { onNudge(0f, stepMm, 0f) },
            )
            AxisStepperRow(
                axis = "Z",
                color = AxisZ,
                valueMm = target.z,
                stepMm = stepMm,
                onMinus = { onNudge(0f, 0f, -stepMm) },
                onPlus = { onNudge(0f, 0f, stepMm) },
            )
        }

        HorizontalDivider(thickness = 1.dp, color = BorderHairline)

        // Wrist Pitch & Branch Controls
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 16.dp, vertical = 12.dp),
            verticalArrangement = Arrangement.spacedBy(12.dp),
        ) {
            Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                Text(
                    text = "WRIST PITCH",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.Medium,
                    color = TextMuted,
                    letterSpacing = 0.5.sp,
                )
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    val isAuto = robotState.ik.pitchMode == PitchMode.AUTO
                    ChipOption(
                        label = "Auto",
                        selected = isAuto,
                        onClick = { onPitchChange(PitchMode.AUTO, 0f) },
                        modifier = Modifier.weight(1f),
                    )
                    listOf(0f to "0°", -90f to "-90°", 90f to "+90°").forEach { (deg, label) ->
                        val selected = !isAuto && kotlin.math.abs(robotState.ik.pitchDeg - deg) < 0.5f
                        ChipOption(
                            label = label,
                            selected = selected,
                            onClick = { onPitchChange(PitchMode.FIXED, deg) },
                            modifier = Modifier.weight(1f),
                        )
                    }
                }
            }

            Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                Text(
                    text = "ELBOW BRANCH",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.Medium,
                    color = TextMuted,
                    letterSpacing = 0.5.sp,
                )
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    IkBranch.entries.forEach { br ->
                        ChipOption(
                            label = br.label,
                            selected = robotState.ik.branch == br,
                            onClick = { onBranchChange(br) },
                            modifier = Modifier.weight(1f),
                        )
                    }
                }
            }
        }

        Spacer(Modifier.height(24.dp))
    }
}

@Composable
private fun AxisBadgeReadout(
    axis: String,
    color: Color,
    valueMm: Float,
    modifier: Modifier = Modifier,
) {
    Column(modifier = modifier) {
        Text(
            text = axis,
            fontSize = 11.sp,
            fontWeight = FontWeight.SemiBold,
            color = color,
        )
        Text(
            text = String.format(Locale.US, "%.1f", valueMm),
            style = TabularReadoutMedium,
        )
    }
}

@Composable
private fun XyJogPad(
    target: Vec3Mm,
    onDragTarget: (Vec3Mm) -> Unit,
    onDragEnd: (Vec3Mm) -> Unit,
    modifier: Modifier = Modifier,
) {
    val haptic = LocalHapticFeedback.current
    val currentTarget by rememberUpdatedState(target)
    val shape = RoundedCornerShape(6.dp)

    // Relative XY jog pad: dragging moves TCP smoothly from its current position
    // Display range maps [-400, 400] mm across the pad
    val rangeMm = XY_RANGE_MM

    Box(
        modifier = modifier
            .clip(shape)
            .background(BgRaised)
            .border(1.dp, BorderHairline, shape)
            .pointerInput(Unit) {
                var activePos = currentTarget
                detectDragGestures(
                    onDragStart = {
                        activePos = currentTarget
                        haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                    },
                    onDrag = { change, dragAmount ->
                        change.consume()
                        val mmPerPx = (rangeMm * 2f) / size.width.coerceAtLeast(1)
                        activePos = Vec3Mm(
                            x = (activePos.x + dragAmount.x * mmPerPx).coerceIn(-rangeMm, rangeMm),
                            y = (activePos.y - dragAmount.y * mmPerPx).coerceIn(-rangeMm, rangeMm),
                            z = activePos.z,
                        )
                        onDragTarget(activePos)
                    },
                    onDragEnd = {
                        onDragEnd(activePos)
                    },
                )
            },
    ) {
        Canvas(modifier = Modifier.fillMaxSize()) {
            val w = size.width
            val h = size.height
            val cx = w / 2f
            val cy = h / 2f

            // Subtle 1dp grid lines (no glow, no gradients)
            for (i in 1..3) {
                val gx = (w / 4f) * i
                val gy = (h / 4f) * i
                drawLine(
                    color = if (i == 2) Color(0xFF343944) else BorderHairline,
                    start = Offset(gx, 0f),
                    end = Offset(gx, h),
                    strokeWidth = 1f,
                )
                drawLine(
                    color = if (i == 2) Color(0xFF343944) else BorderHairline,
                    start = Offset(0f, gy),
                    end = Offset(w, gy),
                    strokeWidth = 1f,
                )
            }

            // Map current TCP XY onto pad
            val px = ((currentTarget.x / rangeMm) * 0.5f + 0.5f).coerceIn(0f, 1f) * w
            val py = ((-currentTarget.y / rangeMm) * 0.5f + 0.5f).coerceIn(0f, 1f) * h

            // Crosshair
            drawLine(AccentBlue.copy(alpha = 0.45f), Offset(px, 0f), Offset(px, h), strokeWidth = 1.5f)
            drawLine(AccentBlue.copy(alpha = 0.45f), Offset(0f, py), Offset(w, py), strokeWidth = 1.5f)

            // Center origin tick
            drawCircle(TextMuted, radius = 3.dp.toPx(), center = Offset(cx, cy))

            // Active TCP reticle
            drawCircle(AccentBlue, radius = 8.dp.toPx(), center = Offset(px, py))
            drawCircle(BgApp, radius = 3.dp.toPx(), center = Offset(px, py))
        }

        Text(
            text = "XY JOG",
            fontSize = 10.sp,
            fontWeight = FontWeight.SemiBold,
            color = TextMuted,
            letterSpacing = 0.5.sp,
            modifier = Modifier
                .align(Alignment.TopStart)
                .padding(8.dp),
        )
        Text(
            text = "+Y",
            fontSize = 10.sp,
            color = AxisY,
            modifier = Modifier
                .align(Alignment.TopCenter)
                .padding(top = 6.dp),
        )
        Text(
            text = "+X",
            fontSize = 10.sp,
            color = AxisX,
            modifier = Modifier
                .align(Alignment.CenterEnd)
                .padding(end = 6.dp),
        )
    }
}

@Composable
private fun ZElevationTrack(
    target: Vec3Mm,
    onDragTarget: (Vec3Mm) -> Unit,
    onDragEnd: (Vec3Mm) -> Unit,
    modifier: Modifier = Modifier,
) {
    val haptic = LocalHapticFeedback.current
    val currentTarget by rememberUpdatedState(target)
    val shape = RoundedCornerShape(6.dp)
    val minZ = 0f
    val maxZ = 450f

    Box(
        modifier = modifier
            .clip(shape)
            .background(BgRaised)
            .border(1.dp, BorderHairline, shape)
            .pointerInput(Unit) {
                var activePos = currentTarget
                detectDragGestures(
                    onDragStart = {
                        activePos = currentTarget
                        haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                    },
                    onDrag = { change, dragAmount ->
                        change.consume()
                        val mmPerPx = (maxZ - minZ) / size.height.coerceAtLeast(1)
                        activePos = Vec3Mm(
                            x = activePos.x,
                            y = activePos.y,
                            z = (activePos.z - dragAmount.y * mmPerPx).coerceIn(minZ, maxZ),
                        )
                        onDragTarget(activePos)
                    },
                    onDragEnd = {
                        onDragEnd(activePos)
                    },
                )
            },
    ) {
        Canvas(modifier = Modifier.fillMaxSize()) {
            val w = size.width
            val h = size.height
            val cx = w / 2f
            val padY = 26.dp.toPx()
            val usableH = (h - padY * 2f).coerceAtLeast(1f)

            drawLine(BorderHairline, Offset(cx, padY), Offset(cx, h - padY), strokeWidth = 2.dp.toPx())

            val norm = ((currentTarget.z - minZ) / (maxZ - minZ)).coerceIn(0f, 1f)
            val py = padY + (1f - norm) * usableH

            drawLine(AxisZ, Offset(cx, py), Offset(cx, h - padY), strokeWidth = 3.dp.toPx())
            drawCircle(AxisZ, radius = 8.dp.toPx(), center = Offset(cx, py))
            drawCircle(BgApp, radius = 3.dp.toPx(), center = Offset(cx, py))
        }

        Text(
            text = "Z",
            fontSize = 11.sp,
            fontWeight = FontWeight.SemiBold,
            color = AxisZ,
            modifier = Modifier
                .align(Alignment.TopCenter)
                .padding(top = 6.dp),
        )
        Text(
            text = String.format(Locale.US, "%.0f", target.z),
            style = TabularReadoutSmall.copy(color = TextPrimary),
            modifier = Modifier
                .align(Alignment.BottomCenter)
                .padding(bottom = 6.dp),
        )
    }
}

@Composable
private fun AxisSliderRow(
    axis: String,
    color: Color,
    valueMm: Float,
    valueRange: ClosedFloatingPointRange<Float>,
    onValueChange: (Float) -> Unit,
    onValueChangeFinished: (Float) -> Unit,
) {
    val clampedValue = valueMm.coerceIn(valueRange.start, valueRange.endInclusive)
    var isDragging by remember { mutableStateOf(false) }
    var dragValue by remember { mutableFloatStateOf(clampedValue) }
    val sliderValue = if (isDragging) dragValue else clampedValue
    val shownValue = if (isDragging) dragValue else valueMm

    Row(
        modifier = Modifier.fillMaxWidth(),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Text(
            text = axis,
            fontSize = 13.sp,
            fontWeight = FontWeight.Bold,
            color = color,
            modifier = Modifier.width(20.dp),
        )
        Slider(
            value = sliderValue,
            onValueChange = { next ->
                isDragging = true
                dragValue = next
                onValueChange(next)
            },
            onValueChangeFinished = {
                val finalVal = dragValue
                isDragging = false
                onValueChangeFinished(finalVal)
            },
            valueRange = valueRange,
            modifier = Modifier.weight(1f),
            colors = SliderDefaults.colors(
                thumbColor = color,
                activeTrackColor = color,
                inactiveTrackColor = BgRaised,
            ),
        )
        Text(
            text = String.format(Locale.US, "%+.1f", shownValue),
            style = TabularReadoutMedium.copy(
                color = TextPrimary,
                textAlign = TextAlign.End,
            ),
            maxLines = 1,
            modifier = Modifier.width(64.dp),
        )
    }
}

@Composable
private fun AxisStepperRow(
    axis: String,
    color: Color,
    valueMm: Float,
    stepMm: Float,
    onMinus: () -> Unit,
    onPlus: () -> Unit,
) {
    val haptic = LocalHapticFeedback.current
    Row(
        modifier = Modifier.fillMaxWidth(),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Text(
            text = axis,
            fontSize = 13.sp,
            fontWeight = FontWeight.Bold,
            color = color,
            modifier = Modifier.width(20.dp),
        )
        Surface(
            modifier = Modifier
                .defaultMinSize(minWidth = 56.dp, minHeight = 48.dp)
                .clickable {
                    haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                    onMinus()
                },
            color = BgRaised,
            shape = RoundedCornerShape(6.dp),
            border = BorderStroke(1.dp, BorderHairline),
        ) {
            Box(contentAlignment = Alignment.Center) {
                Text(
                    text = "-${stepMm.toInt()}",
                    style = TabularReadoutSmall.copy(fontSize = 13.sp, color = TextPrimary),
                )
            }
        }
        Box(
            modifier = Modifier
                .weight(1f)
                .height(48.dp)
                .background(BgSurface, RoundedCornerShape(6.dp))
                .border(1.dp, BorderHairline, RoundedCornerShape(6.dp)),
            contentAlignment = Alignment.Center,
        ) {
            Text(
                text = String.format(Locale.US, "%.1f mm", valueMm),
                style = TabularReadoutMedium,
            )
        }
        Surface(
            modifier = Modifier
                .defaultMinSize(minWidth = 56.dp, minHeight = 48.dp)
                .clickable {
                    haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                    onPlus()
                },
            color = BgRaised,
            shape = RoundedCornerShape(6.dp),
            border = BorderStroke(1.dp, BorderHairline),
        ) {
            Box(contentAlignment = Alignment.Center) {
                Text(
                    text = "+${stepMm.toInt()}",
                    style = TabularReadoutSmall.copy(fontSize = 13.sp, color = TextPrimary),
                )
            }
        }
    }
}

@Composable
private fun ChipOption(
    label: String,
    selected: Boolean,
    onClick: () -> Unit,
    modifier: Modifier = Modifier,
) {
    Surface(
        modifier = modifier
            .defaultMinSize(minHeight = 48.dp)
            .clickable(onClick = onClick),
        color = if (selected) AccentBlueSoft else BgRaised,
        shape = RoundedCornerShape(6.dp),
        border = BorderStroke(1.dp, if (selected) AccentBlueBorder else BorderHairline),
    ) {
        Box(
            modifier = Modifier.padding(horizontal = 4.dp),
            contentAlignment = Alignment.Center,
        ) {
            Text(
                text = label,
                style = TabularReadoutSmall.copy(
                    fontSize = 12.sp,
                    fontWeight = if (selected) FontWeight.SemiBold else FontWeight.Medium,
                    color = if (selected) AccentBlueText else TextSecondary,
                ),
                maxLines = 1,
            )
        }
    }
}
