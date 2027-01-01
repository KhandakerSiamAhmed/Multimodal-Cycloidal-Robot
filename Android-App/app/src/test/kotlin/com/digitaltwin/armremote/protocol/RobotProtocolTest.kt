package com.digitaltwin.armremote.protocol

import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class RobotProtocolTest {

    @Test
    fun encodesAllCommandsToValidJson() {
        val fk = JSONObject(RobotProtocol.encodeCommand(RemoteCommand.FkJoint(JointId.J2, -25.556f)))
        assertEquals("fk_joint", fk.getString("type"))
        assertEquals("J2", fk.getString("joint"))
        assertEquals(-25.56, fk.getDouble("deg"), 1e-4)

        val fkAll = JSONObject(RobotProtocol.encodeCommand(RemoteCommand.FkAll(j1 = 10f, j3 = -40f)))
        assertEquals("fk_all", fkAll.getString("type"))
        assertEquals(10.0, fkAll.getDouble("j1"), 1e-4)
        assertFalse(fkAll.has("j2"))
        assertEquals(-40.0, fkAll.getDouble("j3"), 1e-4)

        val ik = JSONObject(
            RobotProtocol.encodeCommand(
                RemoteCommand.IkTarget(
                    xMm = 200f,
                    yMm = -150f,
                    zMm = 180f,
                    pitchMode = PitchMode.FIXED,
                    pitchDeg = -90f,
                    branch = IkBranch.FRONT_DN,
                ),
            ),
        )
        assertEquals("ik_target", ik.getString("type"))
        assertEquals(200.0, ik.getDouble("x"), 1e-4)
        assertEquals("fixed", ik.getString("pitchMode"))
        assertEquals(-90.0, ik.getDouble("pitchDeg"), 1e-4)
        assertEquals(1, ik.getInt("branch"))

        val nudge = JSONObject(RobotProtocol.encodeCommand(RemoteCommand.IkNudge(10f, 0f, -5f)))
        assertEquals("ik_nudge", nudge.getString("type"))
        assertEquals(10.0, nudge.getDouble("dx"), 1e-4)
        assertEquals(-5.0, nudge.getDouble("dz"), 1e-4)

        val lock = JSONObject(RobotProtocol.encodeCommand(RemoteCommand.J4Lock(true, 0f)))
        assertEquals("j4_lock", lock.getString("type"))
        assertTrue(lock.getBoolean("enabled"))
        assertEquals(0.0, lock.getDouble("deg"), 1e-4)

        assertEquals("estop", JSONObject(RobotProtocol.encodeCommand(RemoteCommand.EStop)).getString("type"))
        assertEquals("home", JSONObject(RobotProtocol.encodeCommand(RemoteCommand.Home)).getString("type"))
    }

    @Test
    fun parsesRobotRemoteV1StateSnapshot() {
        val raw = """
            {
              "type":"state",
              "protocol":"robot-remote-v1",
              "ts":12345,
              "joints":{
                "J1":{"deg":15.2,"motorDeg":167.2,"rpm":5.0,"running":true,"minDeg":null,"maxDeg":null,"status":"verified"},
                "J2":{"deg":-20.0,"motorDeg":-440.0,"rpm":0.0,"running":false,"minDeg":-90,"maxDeg":90,"status":"verified"}
              },
              "tcpMm":[210.5,-190.2,175.0],
              "ik":{"enabled":true,"targetMm":[210.5,-190.2,175.0],"status":"reached","errorMm":0.1,"pitchMode":"fixed","pitchDeg":0,"branch":0,"activeBranch":0,"solver":"analytical"},
              "j4Lock":{"enabled":true,"deg":0,"groundDeg":0.0}
            }
        """.trimIndent()

        val snap = RobotProtocol.parseStateLine(raw)
        assertNotNull(snap)
        snap!!
        assertEquals("twin", snap.source)
        assertEquals(15.2f, snap.joints[JointId.J1]!!.deg, 0.01f)
        assertTrue(snap.joints[JointId.J1]!!.running)
        assertNull(snap.joints[JointId.J1]!!.minDeg)
        assertEquals(-90f, snap.joints[JointId.J2]!!.minDeg!!, 0.01f)
        assertEquals(210.5f, snap.tcpMm.x, 0.01f)
        assertEquals("reached", snap.ik.status)
        assertEquals(PitchMode.FIXED, snap.ik.pitchMode)
        assertEquals(IkBranch.FRONT_UP, snap.ik.branch)
        assertTrue(snap.j4Lock.enabled)
    }

    @Test
    fun parsesEsp32StatusFallbackAndRejectsInvalid() {
        val esp = """{"joint1":42.5,"speed_rpm":12.3,"rssi":-54}"""
        val snap = RobotProtocol.parseStateLine(esp)
        assertNotNull(snap)
        assertEquals("esp32", snap!!.source)
        assertEquals(42.5f, snap.joints[JointId.J1]!!.deg, 0.01f)
        assertEquals(12.3f, snap.joints[JointId.J1]!!.rpm, 0.01f)

        assertEquals(999L, RobotProtocol.parsePongTimestamp("""{"type":"pong","t":999}"""))
        assertNull(RobotProtocol.parseStateLine("not-json"))
        assertNull(RobotProtocol.parseStateLine("""{"hello":"world"}"""))
    }
}
