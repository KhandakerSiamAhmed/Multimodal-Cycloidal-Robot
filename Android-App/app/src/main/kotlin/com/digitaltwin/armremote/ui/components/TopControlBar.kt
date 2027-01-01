package com.digitaltwin.armremote.ui.components

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.digitaltwin.armremote.R
import com.digitaltwin.armremote.transport.ConnectionState
import com.digitaltwin.armremote.transport.TransportKind
import com.digitaltwin.armremote.ui.theme.AccentBlue
import com.digitaltwin.armremote.ui.theme.AccentBlueBorder
import com.digitaltwin.armremote.ui.theme.AccentBlueSoft
import com.digitaltwin.armremote.ui.theme.AccentBlueText
import com.digitaltwin.armremote.ui.theme.BgRaised
import com.digitaltwin.armremote.ui.theme.BgSurface
import com.digitaltwin.armremote.ui.theme.BorderHairline
import com.digitaltwin.armremote.ui.theme.BorderStrong
import com.digitaltwin.armremote.ui.theme.EStopRed
import com.digitaltwin.armremote.ui.theme.StatusOk
import com.digitaltwin.armremote.ui.theme.StatusWarn
import com.digitaltwin.armremote.ui.theme.TabularReadoutSmall
import com.digitaltwin.armremote.ui.theme.TextMuted
import com.digitaltwin.armremote.ui.theme.TextPrimary
import com.digitaltwin.armremote.ui.theme.TextSecondary
import com.digitaltwin.armremote.viewmodel.ControlMode

@Composable
fun TopControlBar(
    connectionState: ConnectionState,
    activeTransport: TransportKind?,
    endpointLabel: String,
    latencyMs: Int?,
    mode: ControlMode,
    onOpenConnection: () -> Unit,
    onHome: () -> Unit,
    onEStop: () -> Unit,
    onModeChange: (ControlMode) -> Unit,
    modifier: Modifier = Modifier,
) {
    val haptic = LocalHapticFeedback.current

    Column(
        modifier = modifier
            .fillMaxWidth()
            .background(BgSurface),
    ) {
        // Safety & connection row
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 12.dp, vertical = 8.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            val dotColor = when (connectionState) {
                ConnectionState.CONNECTED -> StatusOk
                ConnectionState.CONNECTING -> StatusWarn
                ConnectionState.ERROR -> EStopRed
                ConnectionState.DISCONNECTED -> TextMuted
            }
            val statusLabel = when (connectionState) {
                ConnectionState.CONNECTED -> buildString {
                    append(activeTransport?.label ?: "Linked")
                    if (latencyMs != null) append(" · ${latencyMs}ms")
                }
                ConnectionState.CONNECTING -> "Connecting…"
                ConnectionState.ERROR -> "Error"
                ConnectionState.DISCONNECTED -> "Offline"
            }

            Surface(
                modifier = Modifier
                    .weight(1f)
                    .defaultMinSize(minHeight = 48.dp)
                    .clickable(onClick = onOpenConnection),
                color = BgRaised,
                shape = RoundedCornerShape(6.dp),
                border = BorderStroke(1.dp, BorderHairline),
            ) {
                Row(
                    modifier = Modifier.padding(horizontal = 12.dp, vertical = 8.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Image(
                        painter = painterResource(R.drawable.app_logo),
                        contentDescription = "4-DOF Digital Twin logo",
                        contentScale = ContentScale.Crop,
                        modifier = Modifier
                            .size(26.dp)
                            .clip(RoundedCornerShape(4.dp))
                            .border(1.dp, BorderStrong, RoundedCornerShape(4.dp)),
                    )
                    Spacer(Modifier.width(8.dp))
                    Box(
                        modifier = Modifier
                            .size(8.dp)
                            .clip(CircleShape)
                            .background(dotColor),
                    )
                    Spacer(Modifier.width(8.dp))
                    Column(modifier = Modifier.weight(1f)) {
                        Text(
                            text = statusLabel,
                            style = TabularReadoutSmall.copy(
                                fontSize = 12.sp,
                                fontWeight = FontWeight.SemiBold,
                                color = if (connectionState == ConnectionState.CONNECTED) TextPrimary else TextSecondary,
                            ),
                            maxLines = 1,
                            overflow = TextOverflow.Ellipsis,
                        )
                        Text(
                            text = if (connectionState == ConnectionState.DISCONNECTED) "Tap to connect" else endpointLabel,
                            style = TabularReadoutSmall.copy(color = TextMuted),
                            maxLines = 1,
                            overflow = TextOverflow.Ellipsis,
                        )
                    }
                }
            }

            // HOME button (48dp min target)
            Surface(
                modifier = Modifier
                    .defaultMinSize(minWidth = 68.dp, minHeight = 48.dp)
                    .clickable {
                        haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                        onHome()
                    },
                color = BgRaised,
                shape = RoundedCornerShape(6.dp),
                border = BorderStroke(1.dp, BorderStrong),
            ) {
                Box(
                    modifier = Modifier.padding(horizontal = 12.dp),
                    contentAlignment = Alignment.Center,
                ) {
                    Text(
                        text = "HOME",
                        fontSize = 12.sp,
                        fontWeight = FontWeight.SemiBold,
                        color = TextPrimary,
                        letterSpacing = 0.6.sp,
                    )
                }
            }

            // Persistent high-contrast E-Stop button (48dp min target)
            Surface(
                modifier = Modifier
                    .defaultMinSize(minWidth = 74.dp, minHeight = 48.dp)
                    .clickable {
                        haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                        onEStop()
                    },
                color = EStopRed,
                shape = RoundedCornerShape(6.dp),
            ) {
                Box(
                    modifier = Modifier.padding(horizontal = 14.dp),
                    contentAlignment = Alignment.Center,
                ) {
                    Text(
                        text = "STOP",
                        fontSize = 13.sp,
                        fontWeight = FontWeight.Bold,
                        color = TextPrimary,
                        letterSpacing = 0.8.sp,
                    )
                }
            }
        }

        // Mode switcher: FK | IK
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .padding(start = 12.dp, end = 12.dp, bottom = 8.dp),
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            ModeTabButton(
                label = "FK · Joints",
                selected = mode == ControlMode.FK,
                onClick = { onModeChange(ControlMode.FK) },
                modifier = Modifier.weight(1f),
            )
            ModeTabButton(
                label = "IK · Cartesian",
                selected = mode == ControlMode.IK,
                onClick = { onModeChange(ControlMode.IK) },
                modifier = Modifier.weight(1f),
            )
        }

        HorizontalDivider(thickness = 1.dp, color = BorderHairline)
    }
}

@Composable
private fun ModeTabButton(
    label: String,
    selected: Boolean,
    onClick: () -> Unit,
    modifier: Modifier = Modifier,
) {
    Surface(
        modifier = modifier
            .height(48.dp)
            .clickable(onClick = onClick),
        color = if (selected) AccentBlueSoft else BgRaised,
        shape = RoundedCornerShape(6.dp),
        border = BorderStroke(1.dp, if (selected) AccentBlueBorder else BorderHairline),
    ) {
        Box(contentAlignment = Alignment.Center) {
            Text(
                text = label,
                fontSize = 13.sp,
                fontWeight = if (selected) FontWeight.SemiBold else FontWeight.Medium,
                color = if (selected) AccentBlueText else TextSecondary,
                maxLines = 1,
            )
        }
    }
}
