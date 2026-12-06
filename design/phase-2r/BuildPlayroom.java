import com.eteks.sweethome3d.io.DefaultFurnitureCatalog;
import com.eteks.sweethome3d.io.HomeFileRecorder;
import com.eteks.sweethome3d.io.DefaultUserPreferences;
import com.eteks.sweethome3d.swing.PlanComponent;
import com.eteks.sweethome3d.tools.ResourceURLContent;
import com.eteks.sweethome3d.j3d.AbstractPhotoRenderer;
import com.eteks.sweethome3d.j3d.PhotoRenderer;
import com.eteks.sweethome3d.model.*;
import com.eteks.sweethome3d.tools.URLContent;

import javax.imageio.ImageIO;
import java.awt.image.BufferedImage;
import java.io.File;
import java.io.FileOutputStream;
import java.util.Arrays;

public final class BuildPlayroom {
    private static final int CREAM = 0xF3EDE2;
    private static final int TRIM = 0xEAE4D8;
    private final Home home = new Home(250);
    private final DefaultFurnitureCatalog catalog = new DefaultFurnitureCatalog();
    private final File meshes;

    private BuildPlayroom(File meshes) {
        this.meshes = meshes;
    }

    private URLContent content(String path) throws Exception {
        return new URLContent(new File(meshes, path).toURI().toURL());
    }

    private HomePieceOfFurniture mesh(String file, String name, float x, float y,
                                     float w, float d, float h, float z, float angle) throws Exception {
        Content model = new ResourceURLContent(new File(meshes,file+"/"+file+".obj").toURI().toURL(),true);
        CatalogPieceOfFurniture item = new CatalogPieceOfFurniture(name, null, model,
                w, d, h, 0, true, null, null, true, 0, false);
        return place(new HomePieceOfFurniture(item), name, x, y, w, d, h, z, angle);
    }

    private HomePieceOfFurniture catalog(String catalogName, String name, float x, float y,
                                         float w, float d, float h, float z, float angle) {
        for (FurnitureCategory category : catalog.getCategories()) {
            for (CatalogPieceOfFurniture item : category.getFurniture()) {
                if (item.getName().equals(catalogName)) {
                    HomePieceOfFurniture piece = item instanceof CatalogDoorOrWindow
                            ? new HomeDoorOrWindow((CatalogDoorOrWindow)item)
                            : item instanceof CatalogLight ? new HomeLight((CatalogLight)item)
                            : new HomePieceOfFurniture(item);
                    return place(piece, name, x, y, w, d, h, z, angle);
                }
            }
        }
        throw new IllegalArgumentException(catalogName);
    }

    private HomePieceOfFurniture place(HomePieceOfFurniture piece, String name, float x, float y,
                                       float w, float d, float h, float z, float angle) {
        piece.setName(name);
        piece.setX(x);
        piece.setY(y);
        piece.setWidth(w);
        piece.setDepth(d);
        piece.setHeight(h);
        piece.setWidthInPlan(w);
        piece.setDepthInPlan(d);
        piece.setHeightInPlan(h);
        piece.setElevation(z);
        piece.setAngle((float)Math.toRadians(angle));
        if (piece instanceof HomeDoorOrWindow) {
            ((HomeDoorOrWindow)piece).setBoundToWall(true);
        }
        home.addPieceOfFurniture(piece);
        return piece;
    }

    private void build() throws Exception {
        home.setName("Scandinavian toddler playroom");
        home.getEnvironment().setCeillingLightColor(0xA0A0A0);
        float[][] points = {{-7.5f,-7.5f},{507.5f,-7.5f},{507.5f,407.5f},{-7.5f,407.5f}};
        Wall[] walls = new Wall[4];
        for (int i=0; i<4; i++) {
            float[] a = points[i], b = points[(i+1)%4];
            Wall wall = new Wall(a[0],a[1],b[0],b[1],15,250);
            wall.setLeftSideColor(CREAM);
            wall.setRightSideColor(CREAM);
            wall.setRightSideBaseboard(Baseboard.getInstance(1,7,TRIM,null));
            walls[i] = wall;
            home.addWall(wall);
        }
        for (int i=0; i<4; i++) {
            walls[i].setWallAtStart(walls[(i+3)%4]);
            walls[i].setWallAtEnd(walls[(i+1)%4]);
        }
        Room room = new Room(new float[][]{{0,0},{500,0},{500,400},{0,400}});
        room.setName("Playroom");
        room.setFloorVisible(true);
        room.setFloorTexture(new HomeTexture(new CatalogTexture("Natural oak",content("oak.png"),96,96)));
        room.setCeilingVisible(true);
        room.setCeilingColor(0xF8F4EC);
        home.addRoom(room);
        home.addDimensionLine(new DimensionLine(0,400,500,400,41));
        home.addDimensionLine(new DimensionLine(0,0,0,400,41));

        catalog("Door frame","Open doorway",100,407.5f,104,21,213,0,0);
        catalog("Double window","Double casement window",260,-7.5f,168,32,106,104,0);
        catalog("Plant","Potted plant",466,42,44,39,62,0,0);

        mesh("sofa","Sage two-seater",236,48,176,76,76,0,0);
        mesh("shelf","Toy cubbies",23,230,114,36,59,0,-90);
        mesh("bookcase","Front-facing books",69,17,68,25,65,0,0);
        mesh("table","Round activity table",435,271,72,72,50,0,0);
        mesh("chair","Child chair north",434,221,29,28,50,0,0);
        mesh("chair","Child chair south",434,321,29,28,50,0,180);
        mesh("rug","Oatmeal play rug",247,205,208,150,.73f,0,0);
        mesh("basket","Woven toy basket",56,335,41,41,30,0,0);
        mesh("ball","Mustard play ball",320,256,14,14,14,.73f,0);
        mesh("blocks","Stacked play blocks",430,271,22,16,9,50,0);
        mesh("teddy","Teddy bear",24,230,24,19,30,59,-90);
        mesh("art0","Framed hills",394,1.4f,30,2.4f,37,142,0);
        mesh("art1","Framed sun",431,1.4f,30,2.4f,37,137,0);
        mesh("bunting","Pastel bunting",261,1.2f,132,.5f,24,216,0);

        HomeLight light = (HomeLight)catalog("White light source","Soft overhead fill",
                245,208,50,50,5,216,0);
        light.setPower(.11f);
        HomeLight doorwayFill = (HomeLight)catalog("White light source","Soft doorway fill",
                120,332,42,42,5,186,0);
        doorwayFill.setPower(.065f);

        Camera front = view("Toward the sofa and storage",350,391,160,144,129,98,87);
        Camera reverse = view("Toward the activity table",44,326,150,358,181,100,86);
        home.setStoredCameras(Arrays.asList(front,reverse));
        home.getObserverCamera().setCamera(front);
        home.setCamera(home.getObserverCamera());
    }

    private static Camera view(String name, float x, float y, float z, float tx, float ty,
                               float tz, float fov) {
        Camera c = new Camera(x,y,z,(float)Math.atan2(x-tx,ty-y),
                (float)Math.atan2(z-tz,Math.hypot(tx-x,ty-y)),(float)Math.toRadians(fov));
        c.setName(name);
        c.setTime(1786975200000L);
        c.setLens(Camera.Lens.PINHOLE);
        return c;
    }

    private static void render(Home home, File output) throws Exception {
        DefaultUserPreferences preferences = new DefaultUserPreferences();
        preferences.setFurnitureViewedFromTop(true);
        try (FileOutputStream plan = new FileOutputStream(new File(output,"floor-plan.svg"))) {
            new PlanComponent(home,preferences,null).exportToSVG(plan);
        }
        PhotoRenderer renderer = new PhotoRenderer(home, AbstractPhotoRenderer.Quality.LOW);
        try {
            int index = 0;
            for (Camera camera : home.getStoredCameras()) {
                BufferedImage image = new BufferedImage(1000,700,BufferedImage.TYPE_INT_RGB);
                renderer.render(image,camera,null);
                ImageIO.write(image,"png",new File(output,++index == 1 ? "interior-doorway.png" : "interior-table.png"));
            }
        } finally {
            renderer.dispose();
        }
    }

    public static void main(String[] args) throws Exception {
        File output = new File(args[1]);
        File project = new File(output,"toddler_playroom.sh3d");
        HomeFileRecorder recorder = new HomeFileRecorder(9,false,null,false,true,false);
        if (!"render".equals(args[2])) {
            BuildPlayroom scene = new BuildPlayroom(new File(args[0]));
            scene.build();
            recorder.writeHome(scene.home,project.getAbsolutePath());
        }
        Home reopened = recorder.readHome(project.getAbsolutePath());
        System.out.printf("Reopened %s with %d walls, %d rooms, %d objects and %d saved cameras%n",
                project,reopened.getWalls().size(),reopened.getRooms().size(),
                reopened.getFurniture().size(),reopened.getStoredCameras().size());
        if (!"save".equals(args[2])) {
            render(reopened,output);
        }
        System.exit(0);
    }
}
