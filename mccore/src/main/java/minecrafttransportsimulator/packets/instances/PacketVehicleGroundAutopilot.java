package minecrafttransportsimulator.packets.instances;

import io.netty.buffer.ByteBuf;
import minecrafttransportsimulator.entities.instances.EntityVehicleF_Physics;
import minecrafttransportsimulator.mcinterface.AWrapperWorld;
import minecrafttransportsimulator.packets.components.APacketEntity;
import minecrafttransportsimulator.systems.navigation.GroundAutopilot;
import minecrafttransportsimulator.systems.navigation.GroundAutopilot.ScriptedRoute;

/**
 * Packet sent from the server to clients with a compact scripted ground route for {@link GroundAutopilot}
 * (Mode 2), so clients and server move the vehicle identically without rubber-banding.  An empty pose count
 * clears the client's scripted route.
 *
 * @author HazedNapkin
 */
public class PacketVehicleGroundAutopilot extends APacketEntity<EntityVehicleF_Physics> {
    private static final int MAX_POSES = 2048;

    private final ScriptedRoute route;
    private final float along;
    private final float speed;

    public PacketVehicleGroundAutopilot(EntityVehicleF_Physics vehicle, ScriptedRoute route, float along, float speed) {
        super(vehicle);
        this.route = route;
        this.along = along;
        this.speed = speed;
    }

    public PacketVehicleGroundAutopilot(ByteBuf buf) {
        super(buf);
        int count = Math.min(buf.readShort() & 0xFFFF, MAX_POSES);
        if (count == 0) {
            this.route = null;
            this.along = 0;
            this.speed = 0;
            return;
        }
        this.along = buf.readFloat();
        this.speed = buf.readFloat();
        float skidDir = buf.readFloat();
        float skidAngle = buf.readFloat();
        float skidBraking = buf.readFloat();
        float skidDistance = buf.readFloat();
        float skidRoll = buf.readFloat();
        float skidPitch = buf.readFloat();
        float goalYaw = buf.readFloat();
        float[] x = new float[count];
        float[] y = new float[count];
        float[] z = new float[count];
        float[] yaw = new float[count];
        float[] curvature = new float[count];
        float[] speeds = new float[count];
        for (int i = 0; i < count; ++i) {
            x[i] = buf.readFloat();
            y[i] = buf.readFloat();
            z[i] = buf.readFloat();
            yaw[i] = buf.readFloat();
            curvature[i] = buf.readFloat();
            speeds[i] = buf.readFloat();
        }
        this.route = new ScriptedRoute(x, y, z, yaw, curvature, speeds, skidDir, skidAngle, skidBraking, skidDistance, skidRoll, skidPitch, goalYaw);
    }

    @Override
    public void writeToBuffer(ByteBuf buf) {
        super.writeToBuffer(buf);
        if (route == null || route.x.length == 0) {
            buf.writeShort(0);
            return;
        }
        int count = Math.min(route.x.length, MAX_POSES);
        buf.writeShort(count);
        buf.writeFloat(along);
        buf.writeFloat(speed);
        buf.writeFloat(route.skidDir);
        buf.writeFloat(route.skidAngle);
        buf.writeFloat(route.skidBraking);
        buf.writeFloat(route.skidDistance);
        buf.writeFloat(route.skidRoll);
        buf.writeFloat(route.skidPitch);
        buf.writeFloat(route.goalYaw);
        for (int i = 0; i < count; ++i) {
            buf.writeFloat(route.x[i]);
            buf.writeFloat(route.y[i]);
            buf.writeFloat(route.z[i]);
            buf.writeFloat(route.yaw[i]);
            buf.writeFloat(route.curvature[i]);
            buf.writeFloat(route.speed[i]);
        }
    }

    @Override
    public boolean handle(AWrapperWorld world, EntityVehicleF_Physics vehicle) {
        GroundAutopilot.applyClientRoute(vehicle, route, along, speed);
        return false;
    }
}
