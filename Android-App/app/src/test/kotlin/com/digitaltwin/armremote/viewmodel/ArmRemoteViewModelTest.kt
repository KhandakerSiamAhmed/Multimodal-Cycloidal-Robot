package com.digitaltwin.armremote.viewmodel

import com.digitaltwin.armremote.protocol.JointId
import com.digitaltwin.armremote.protocol.Vec3Mm
import com.digitaltwin.armremote.transport.ConnectionState
import com.digitaltwin.armremote.transport.RobotTransport
import com.digitaltwin.armremote.transport.TransportKind
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.test.StandardTestDispatcher
import kotlinx.coroutines.test.advanceUntilIdle
import kotlinx.coroutines.test.resetMain
import kotlinx.coroutines.test.runTest
import kotlinx.coroutines.test.setMain
import org.json.JSONObject
import org.junit.After
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test

private class FakeTransport : RobotTransport {
    override val kind: TransportKind = TransportKind.WIFI_TWIN_WS
    override val connectionState = MutableStateFlow(ConnectionState.CONNECTED)
    override val errorMessage = MutableStateFlow<String?>(null)
    override val latencyMs = MutableStateFlow<Int?>(10)
    override val incomingLines = MutableSharedFlow<String>(extraBufferCapacity = 16)
    val sentLines = mutableListOf<String>()

    override fun sendLine(line: String): Boolean {
        sentLines.add(line)
        return true
    }

    override fun disconnect() {
        connectionState.value = ConnectionState.DISCONNECTED
    }
}

@OptIn(ExperimentalCoroutinesApi::class)
class ArmRemoteViewModelTest {
    private val testDispatcher = StandardTestDispatcher()

    @Before
    fun setup() {
        Dispatchers.setMain(testDispatcher)
    }

    @After
    fun tearDown() {
        Dispatchers.resetMain()
    }

    @Test
    fun fkJointClampsAndRespectsJ4Lock() = runTest {
        val fake = FakeTransport()
        val vm = ArmRemoteViewModel()
        vm.attachTransport(fake, "test:5173")
        advanceUntilIdle()

        vm.setJointAngleDeg(JointId.J1, 240f, immediate = true)
        assertEquals(180f, vm.uiState.value.robotState.joints[JointId.J1]!!.deg, 0.01f)
        val cmd1 = JSONObject(fake.sentLines.last())
        assertEquals("fk_joint", cmd1.getString("type"))
        assertEquals("J1", cmd1.getString("joint"))
        assertEquals(180.0, cmd1.getDouble("deg"), 0.01)

        // Enable J4 Lock -> manual J4 jog should be blocked
        vm.setJ4Lock(true, 0f)
        val sentBefore = fake.sentLines.size
        vm.setJointAngleDeg(JointId.J4, 45f, immediate = true)
        assertEquals(sentBefore, fake.sentLines.size)
        assertEquals(0f, vm.uiState.value.robotState.joints[JointId.J4]!!.deg, 0.01f)
    }

    @Test
    fun ikTargetNudgeEStopAndHomeDispatchImmediately() = runTest {
        val fake = FakeTransport()
        val vm = ArmRemoteViewModel()
        vm.attachTransport(fake, "test:5173")
        advanceUntilIdle()

        vm.setIkTargetMm(Vec3Mm(200f, -100f, 150f), immediate = true)
        vm.nudgeIkMm(dx = 10f, dz = -5f)
        assertEquals(210f, vm.uiState.value.robotState.ik.targetMm.x, 0.01f)
        assertEquals(145f, vm.uiState.value.robotState.ik.targetMm.z, 0.01f)
        assertEquals("ik_nudge", JSONObject(fake.sentLines.last()).getString("type"))

        vm.sendEStop()
        assertEquals("estop", JSONObject(fake.sentLines.last()).getString("type"))

        vm.sendHome()
        assertEquals("home", JSONObject(fake.sentLines.last()).getString("type"))
        assertTrue(fake.sentLines.isNotEmpty())
    }

    @Test
    fun ikSingleAxisUpdatesPreserveOtherAxes() = runTest {
        val fake = FakeTransport()
        val vm = ArmRemoteViewModel()
        vm.attachTransport(fake, "test:5173")
        advanceUntilIdle()

        val initial = Vec3Mm(120f, -80f, 190f)
        vm.setIkTargetMm(initial, immediate = true)

        vm.setIkTargetMm(vm.uiState.value.robotState.ik.targetMm.copy(x = 245.5f), immediate = true)
        val afterX = vm.uiState.value.robotState.ik.targetMm
        assertEquals(245.5f, afterX.x, 0.01f)
        assertEquals(-80f, afterX.y, 0.01f)
        assertEquals(190f, afterX.z, 0.01f)
        val xCmd = JSONObject(fake.sentLines.last())
        assertEquals("ik_target", xCmd.getString("type"))
        assertEquals(245.5, xCmd.getDouble("x"), 0.01)
        assertEquals(-80.0, xCmd.getDouble("y"), 0.01)
        assertEquals(190.0, xCmd.getDouble("z"), 0.01)

        vm.setIkTargetMm(vm.uiState.value.robotState.ik.targetMm.copy(y = -210.25f), immediate = true)
        val afterY = vm.uiState.value.robotState.ik.targetMm
        assertEquals(245.5f, afterY.x, 0.01f)
        assertEquals(-210.25f, afterY.y, 0.01f)
        assertEquals(190f, afterY.z, 0.01f)
        val yCmd = JSONObject(fake.sentLines.last())
        assertEquals("ik_target", yCmd.getString("type"))
        assertEquals(245.5, yCmd.getDouble("x"), 0.01)
        assertEquals(-210.25, yCmd.getDouble("y"), 0.01)
        assertEquals(190.0, yCmd.getDouble("z"), 0.01)
    }
}
