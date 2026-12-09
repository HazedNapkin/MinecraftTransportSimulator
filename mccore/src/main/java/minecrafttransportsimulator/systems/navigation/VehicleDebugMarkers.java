package minecrafttransportsimulator.systems.navigation;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.WeakHashMap;

import minecrafttransportsimulator.baseclasses.BoundingBox;
import minecrafttransportsimulator.baseclasses.ColorRGB;
import minecrafttransportsimulator.baseclasses.Point3D;
import minecrafttransportsimulator.baseclasses.TransformationMatrix;
import minecrafttransportsimulator.entities.instances.EntityVehicleF_Physics;
import minecrafttransportsimulator.mcinterface.InterfaceManager;
import minecrafttransportsimulator.packets.instances.PacketVehicleDebugMarkerChange;

/**
 * Shows points in the world on a vehicle, for debugging whatever planned them, like a route it means to drive.  The
 * server sends a vehicle's markers to clients, and they draw them as small boxes along with the vehicle's hitboxes
 * (F3+B).  A vehicle's markers stay until the next ones sent for it replace them.
 * <p>
 * This always sends: whatever uses it decides whether debugging is on, as summoning does with its summonDebug config.
 *
 * @author HazedNapkin
 */
public final class VehicleDebugMarkers {
    /**Most markers sent at once, so a huge plan can't make a huge packet.**/
    public static final int MAX_MARKERS = 2048;
    private static final double MARKER_RADIUS = 0.15;

    /**What a marker shows, which sets its color.  Sent by ordinal, so add new kinds at the end.**/
    public enum Kind {
        /**A point on the route.**/
        PATH(ColorRGB.GREEN),
        /**Where the route ends.**/
        GOAL(ColorRGB.BLUE),
        /**Where the route starts.**/
        START(ColorRGB.YELLOW),
        /**A spot that was considered.**/
        CANDIDATE(ColorRGB.ORANGE),
        /**A place the planner aimed for.**/
        TARGET(ColorRGB.CYAN),
        /**A spot that was ruled out.**/
        REJECTED(ColorRGB.RED),
        /**The outline of the shape planning thinks the vehicle has.**/
        SHAPE(ColorRGB.MAGENTA);

        final ColorRGB color;

        Kind(ColorRGB color) {
            this.color = color;
        }
    }

    /**Markers each vehicle is showing on this client.**/
    private static final Map<EntityVehicleF_Physics, List<Marker>> shown = new WeakHashMap<>();

    private VehicleDebugMarkers() {
    }

    /**Sends the markers to every client, replacing the vehicle's old ones.  Server only.**/
    public static void send(EntityVehicleF_Physics vehicle, List<Marker> markers) {
        InterfaceManager.packetInterface.sendToAllClients(new PacketVehicleDebugMarkerChange(vehicle, markers.size() > MAX_MARKERS ? markers.subList(0, MAX_MARKERS) : markers));
    }

    /**Makes markers of the kind at each of the points.**/
    public static List<Marker> markers(List<Point3D> points, Kind kind) {
        List<Marker> markers = new ArrayList<>();
        for (Point3D point : points) {
            markers.add(new Marker(point, kind));
        }
        return markers;
    }

    /**Sets the markers the vehicle shows.  Client only.**/
    public static void show(EntityVehicleF_Physics vehicle, List<Marker> markers) {
        shown.put(vehicle, markers);
    }

    /**Draws the vehicle's markers, if it has any.  Called with the transform its hitboxes are drawn with.  Client only.**/
    public static void render(EntityVehicleF_Physics vehicle, TransformationMatrix transform) {
        for (Marker marker : shown.getOrDefault(vehicle, Collections.emptyList())) {
            marker.box.renderWireframe(vehicle, transform, null, marker.kind.color);
        }
    }

    /**A point to mark, and what it shows.**/
    public static final class Marker {
        public final Point3D position;
        public final Kind kind;
        private final BoundingBox box;

        public Marker(Point3D position, Kind kind) {
            this.position = position;
            this.kind = kind;
            this.box = new BoundingBox(position.copy().add(0, MARKER_RADIUS, 0), MARKER_RADIUS);
        }
    }
}
