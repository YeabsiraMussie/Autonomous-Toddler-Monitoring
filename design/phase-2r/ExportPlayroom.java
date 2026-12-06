import com.eteks.sweethome3d.io.HomeFileRecorder;
import com.eteks.sweethome3d.j3d.OBJWriter;
import com.eteks.sweethome3d.j3d.Object3DBranchFactory;
import com.eteks.sweethome3d.model.Home;
import com.eteks.sweethome3d.model.HomeLight;
import com.eteks.sweethome3d.model.HomePieceOfFurniture;
import com.eteks.sweethome3d.model.Room;
import com.eteks.sweethome3d.model.Wall;
import java.io.File;
import java.util.Locale;
import javax.media.j3d.Node;

public final class ExportPlayroom {
    public static void main(String[] args) throws Exception {
        Home home = new HomeFileRecorder().readHome(args[0]);
        Object3DBranchFactory factory = new Object3DBranchFactory();
        OBJWriter writer = new OBJWriter(new File(args[1]),
                "Phase 2R approved room. Centimetres, Y up, positive Z south.", 5);
        try {
            int index = 0;
            for (Wall wall : home.getWalls()) {
                writer.writeNode((Node)factory.createObject3D(home, wall, true),
                        "wall_" + index++);
            }
            for (Room room : home.getRooms()) {
                writer.writeNode((Node)factory.createObject3D(home, room, true), "room");
            }
            for (HomePieceOfFurniture piece : home.getFurniture()) {
                if (!(piece instanceof HomeLight)) {
                    // OBJWriter otherwise exports the reversed normals used by the
                    // desktop viewer's back-face option on our original meshes.
                    if (piece.getCatalogId() == null && !piece.getName().equals("Pastel bunting")) {
                        piece.setBackFaceShown(false);
                    }
                    String name = piece.getName().toLowerCase(Locale.ROOT)
                            .replaceAll("[^a-z0-9]+", "_");
                    writer.writeNode((Node)factory.createObject3D(home, piece, true), name);
                }
            }
        } finally {
            writer.close();
        }
        System.exit(0);
    }
}
