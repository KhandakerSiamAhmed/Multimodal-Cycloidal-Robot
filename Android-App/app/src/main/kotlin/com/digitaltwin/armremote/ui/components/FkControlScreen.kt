package com.digitaltwin.armremote.ui.components

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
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
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.digitaltwin.armremote.protocol.J4LockState
import com.digitaltwin.armremote.protocol.JointId
import com.digitaltwin.armremote.protocol.JointState
import com.digitaltwin.armremote.protocol.RobotStateSnapshot
import com.digitaltwin.armremote.ui.theme.AccentBlue
import com.digitaltwin.armremote.ui.theme.AccentBlueBorder
import com.digitaltwin.armremote.ui.theme.AccentBlueSoft
import com.digitaltwin.armremote.ui.theme.AccentBlueText
import com.digitaltwin.armremote.ui.theme.BgApp
import com.digitaltwin.armremote.ui.theme.BgRaised
import com.digitaltwin.armremote.ui.theme.BgSurface
import com.digitaltwin.armremote.ui.theme.BorderHairline
import com.digitaltwin.armremote.ui.theme.BorderStrong
import com.digitaltwin.armremote.ui.theme.StatusWarn
import com.digitaltwin.armremote.ui.theme.StatusWarnSoft
import com.digitaltwin.armremote.ui.theme.StatusWarnText
import com.digitaltwin.armremote.ui.theme.TabularReadoutLarge
import com.digitaltwin.armremote.ui.theme.TabularReadoutSmall
import com.digitaltwin.armremote.ui.theme.TextMuted
import com.digitaltwin.armremote.ui.theme.TextPrimary
import com.digitaltwin.armremote.ui.theme.TextSecondary
import java.util.Locale

@Composable
fun FkControlScreen(
    robotState: RobotStateSnapshot,
    onJointChange: (JointId, Float, Boolean) -> Unit,
    onJointNudge: (JointId, Float) -> Unit,
    onJ4LockChange: (Boolean, Float?) -> Unit,
    modifier: Modifier = Modifier,
) {
    Column(
        modifier = modifier
            .fillMaxSize()
            .background(BgApp)
            .verticalScroll(rememberScrollState()),
    ) {
        J4LockStrip(
            j4Lock = robotState.j4Lock,
            onToggle = { enabled -> onJ4LockChange(enabled, null) },
            onPreset = { deg -> onJ4LockChange(true, deg) },
        )
        HorizontalDivider(thickness = 1.dp, color = BorderHairline)

        JointId.entries.forEach { jointId ->
            val js = robotState.joints[jointId] ?: JointState()
            val isLocked = jointId == JointId.J4 && robotState.j4Lock.enabled
            JointRow(
                jointId = jointId,
                state = js,
                locked = isLocked,
                lockedGroundDeg = if (isLocked) robotState.j4Lock.deg else null,
                onSliderChange = { deg -> onJointChange(jointId, deg, false) },
                onSliderCommit = { deg -> onJointChange(jointId, deg, true) },
                onNudge = { delta -> onJointNudge(jointId, delta) },
                onZero = { onJointChange(jointId, 0f, true) },
            )
            HorizontalDivider(thickness = 1.dp, color = BorderHairline)
        }

        Spacer(Modifier.height(24.dp))
    }
}

@Composable
private fun J4LockStrip(
    j4Lock: J4LockState,
    onToggle: (Boolean) -> Unit,
    onPreset: (Float) -> Unit,
) {
    val haptic = LocalHapticFeedback.current
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .background(BgSurface)
            .padding(horizontal = 12.dp, vertical = 8.dp),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        Surface(
            modifier = Modifier
                .defaultMinSize(minHeight = 48.dp)
                .clickable {
                    haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                    onToggle(!j4Lock.enabled)
                },
            color = if (j4Lock.enabled) StatusWarnSoft else BgRaised,
            shape = RoundedCornerShape(6.dp),
            border = BorderStroke(1.dp, if (j4Lock.enabled) StatusWarn else BorderHairline),
        ) {
            Box(
                modifier = Modifier.padding(horizontal = 12.dp),
                contentAlignment = Alignment.Center,
            ) {
                Text(
                    text = if (j4Lock.enabled) "J4 LOCKED" else "J4 LOCK",
                    fontSize = 11.sp,
                    fontWeight = FontWeight.SemiBold,
                    color = if (j4Lock.enabled) StatusWarnText else TextSecondary,
                    letterSpacing = 0.4.sp,
                )
            }
        }

        listOf(0f to "0°", -90f to "-90°", 90f to "+90°").forEach { (deg, label) ->
            val selected = j4Lock.enabled && kotlin.math.abs(j4Lock.deg - deg) < 0.5f
            Surface(
                modifier = Modifier
                    .defaultMinSize(minWidth = 48.dp, minHeight = 48.dp)
                    .clickable {
                        haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                        onPreset(deg)
                    },
                color = if (selected) AccentBlueSoft else BgRaised,
                shape = RoundedCornerShape(6.dp),
                border = BorderStroke(1.dp, if (selected) AccentBlueBorder else BorderHairline),
            ) {
                Box(contentAlignment = Alignment.Center) {
                    Text(
                        text = label,
                        style = TabularReadoutSmall.copy(
                            fontSize = 12.sp,
                            color = if (selected) AccentBlueText else TextSecondary,
                        ),
                    )
                }
            }
        }

        Spacer(Modifier.weight(1f))

        Column(horizontalAlignment = Alignment.End) {
            Text(
                text = "GND",
                fontSize = 10.sp,
                fontWeight = FontWeight.Medium,
                color = TextMuted,
            )
            Text(
                text = j4Lock.groundDeg?.let { String.format(Locale.US, "%+.1f°", it) } ?: "—",
                style = TabularReadoutSmall.copy(
                    fontSize = 12.sp,
                    color = if (j4Lock.enabled) StatusWarnText else TextPrimary,
                ),
            )
        }
    }
}

@Composable
private fun JointRow(
    jointId: JointId,
    state: JointState,
    locked: Boolean,
    lockedGroundDeg: Float?,
    onSliderChange: (Float) -> Unit,
    onSliderCommit: (Float) -> Unit,
    onNudge: (Float) -> Unit,
    onZero: () -> Unit,
) {
    val haptic = LocalHapticFeedback.current
    val minDeg = state.minDeg ?: -180f
    val maxDeg = state.maxDeg ?: 180f
    val sliderVal = state.deg.coerceIn(minDeg, maxDeg)

    Column(
        modifier = Modifier
            .fillMaxWidth()
            .background(BgApp)
            .padding(horizontal = 16.dp, vertical = 12.dp),
    ) {
        // Header row: Joint badge + label + ratio on left; angle + 0° reset on right
        Row(
            modifier = Modifier.fillMaxWidth(),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Box(
                modifier = Modifier
                    .background(BgRaised, RoundedCornerShape(4.dp))
                    .padding(horizontal = 8.dp, vertical = 4.dp),
            ) {
                Text(
                    text = jointId.wireName,
                    fontSize = 12.sp,
                    fontWeight = FontWeight.SemiBold,
                    color = AccentBlueText,
                )
            }
            Spacer(Modifier.width(8.dp))
            Column(modifier = Modifier.weight(1f)) {
                Text(
                    text = jointId.label,
                    fontSize = 13.sp,
                    fontWeight = FontWeight.SemiBold,
                    color = TextPrimary,
                )
                Text(
                    text = if (locked && lockedGroundDeg != null) {
                        "Ratio ${jointId.ratioLabel} · Locked ${String.format(Locale.US, "%+.0f°", lockedGroundDeg)} gnd"
                    } else {
                        "Ratio ${jointId.ratioLabel}"
                    },
                    style = TabularReadoutSmall.copy(
                        color = if (locked) StatusWarnText else TextMuted,
                    ),
                )
            }

            Text(
                text = String.format(Locale.US, "%+.1f°", state.deg),
                style = TabularReadoutLarge.copy(
                    color = if (locked) StatusWarnText else TextPrimary,
                ),
            )
            Spacer(Modifier.width(8.dp))
            Surface(
                modifier = Modifier
                    .defaultMinSize(minWidth = 48.dp, minHeight = 48.dp)
                    .clickable(enabled = !locked) {
                        haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                        onZero()
                    },
                color = BgRaised,
                shape = RoundedCornerShape(6.dp),
                border = BorderStroke(1.dp, BorderHairline),
            ) {
                Box(contentAlignment = Alignment.Center) {
                    Text(
                        text = "0°",
                        style = TabularReadoutSmall.copy(
                            fontSize = 12.sp,
                            color = if (locked) TextMuted else TextSecondary,
                        ),
                    )
                }
            }
        }

        Spacer(Modifier.height(4.dp))

        // Slider row with -5° / +5° precision buttons (48dp targets)
        Row(
            modifier = Modifier.fillMaxWidth(),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            StepButton(
                text = "-5°",
                enabled = !locked,
                onClick = {
                    haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                    onNudge(-5f)
                },
            )
            Slider(
                value = sliderVal,
                onValueChange = onSliderChange,
                onValueChangeFinished = { onSliderCommit(sliderVal) },
                valueRange = minDeg..maxDeg,
                enabled = !locked,
                modifier = Modifier.weight(1f),
                colors = SliderDefaults.colors(
                    thumbColor = if (locked) BorderStrong else AccentBlue,
                    activeTrackColor = if (locked) BorderStrong else AccentBlue,
                    inactiveTrackColor = BgRaised,
                    disabledThumbColor = BorderStrong,
                    disabledActiveTrackColor = BorderHairline,
                    disabledInactiveTrackColor = BgRaised,
                ),
            )
            StepButton(
                text = "+5°",
                enabled = !locked,
                onClick = {
                    haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                    onNudge(5f)
                },
            )
        }

        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
        ) {
            Text(
                text = String.format(
                    Locale.US,
                    "Motor %+.1f° · %.1f RPM",
                    state.motorDeg,
                    state.rpm,
                ),
                style = TabularReadoutSmall.copy(color = TextMuted),
            )
            Text(
                text = String.format(Locale.US, "%.0f° … %.0f°", minDeg, maxDeg),
                style = TabularReadoutSmall.copy(color = TextMuted),
            )
        }
    }
}

@Composable
private fun StepButton(
    text: String,
    enabled: Boolean,
    onClick: () -> Unit,
) {
    Surface(
        modifier = Modifier
            .defaultMinSize(minWidth = 48.dp, minHeight = 48.dp)
            .clickable(enabled = enabled, onClick = onClick),
        color = BgRaised,
        shape = RoundedCornerShape(6.dp),
        border = BorderStroke(1.dp, BorderHairline),
    ) {
        Box(
            modifier = Modifier.padding(horizontal = 8.dp),
            contentAlignment = Alignment.Center,
        ) {
            Text(
                text = text,
                style = TabularReadoutSmall.copy(
                    fontSize = 12.sp,
                    color = if (enabled) TextPrimary else TextMuted,
                ),
            )
        }
    }
}
