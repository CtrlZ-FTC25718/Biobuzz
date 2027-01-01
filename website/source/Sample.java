import java.lang.reflect.*; import java.util.*; import java.io.*; import com.pedropathing.paths.Path; import com.pedropathing.math.Pose;
public class Sample {
  static String n(double v){ return String.format(Locale.US,"%.2f",v); }
  static String pose(Pose p){ return "["+n(p.x())+","+n(p.y())+","+n(Math.toDegrees(p.heading()))+"]"; }
  static String path(Path p){ StringBuilder b=new StringBuilder("["); for(int i=0;i<=60;i++){ if(i>0)b.append(","); b.append(pose(p.get(i/60.0))); } return b.append("]").toString(); }
  public static void main(String[] a) throws Exception { StringBuilder out=new StringBuilder("{"); boolean f1=true;
    for(String c:new String[]{"BlueNorthAuto","RedSouthAuto","BlueNorthAutoGarden","BlueSouthAuto","BluePark","FlowerIntakeAuto"}){ Class<?> k=Class.forName("org.firstinspires.ftc.teamcode.auto."+c);
      out.append(f1?"":",").append("\n\""+c+"\":{"); f1=false; StringBuilder P=new StringBuilder(), W=new StringBuilder(), C=new StringBuilder();
      for(Field f:k.getDeclaredFields()){ if(!Modifier.isStatic(f.getModifiers()))continue; f.setAccessible(true); Object o=f.get(null);
        if(o instanceof Pose) P.append(P.length()>0?",":"").append("\""+f.getName()+"\":"+pose((Pose)o));
        else if(o instanceof Path) W.append(W.length()>0?",\n":"").append("\""+f.getName()+"\":"+path((Path)o));
        else if(o instanceof Double) C.append(C.length()>0?",":"").append("\""+f.getName()+"\":"+o); }
      out.append("\"poses\":{"+P+"},\n\"consts\":{"+C+"},\n\"paths\":{"+W+"}"); 
      Method m=null; for(Method q:k.getDeclaredMethods()) if(q.getName().equals("getFreeParkPath")&&Modifier.isStatic(q.getModifiers())||q.getName().equals("getParkPathDown")) m=q;
      if(m!=null){ m.setAccessible(true); out.append(",\n\"park\":{"); double[][] from=c.startsWith("Red")?new double[][]{{56,19,180},{29,48,180},{48,119,90}}:c.contains("Garden")?new double[][]{{88,109.5,0},{115,96,0},{96,29,-90}}:new double[][]{{88,125,0},{115,96,0},{96,25,-90}}; String[] nm=c.startsWith("Red")?new String[]{"from SOUTH_NEAR","from WEST_CLEAR","from NORTH"}:new String[]{"from NORTH_NEAR","from EAST_CLEAR","from the south flower"};
        for(int i=0;i<3;i++) out.append(i>0?",\n":"").append("\""+nm[i]+"\":"+path((Path)m.invoke(null,new Pose(from[i][0],from[i][1],Math.toRadians(from[i][2]))))); out.append("}"); }
      out.append("}"); }
    // FieldRoute
    Class<?> r=Class.forName("org.firstinspires.ftc.teamcode.field.FieldRoute"); Method to=r.getMethod("to",Pose.class,Pose.class,double.class); Field ff=r.getDeclaredField("FLOWERS"); ff.setAccessible(true); Pose[] fl=(Pose[])ff.get(null);
    double[][] s={{20,20,45},{120,125,180},{72,20,90},{124,40,0},{30,72,0},{8.6,10.5,-90}}; out.append(",\n\"FieldRoute\":{\"flowers\":["); for(int i=0;i<4;i++)out.append(i>0?",":"").append(pose(fl[i])); out.append("],\"examples\":["); boolean g=true;
    for(double[] q:s)for(int i=0;i<4;i++)for(double fr:new double[]{10,19}){ Pose p=new Pose(q[0],q[1],Math.toRadians(q[2])); Path t=(Path)to.invoke(null,p,fl[i],fr); out.append(g?"":",\n").append("{\"from\":"+pose(p)+",\"to\":"+i+",\"front\":"+(int)fr+",\"path\":"+(t==null?"null":path(t))+"}"); g=false; }
    out.append("]}");
    Method v=Class.forName("org.firstinspires.ftc.teamcode.shooter.ShooterConfig").getDeclaredMethod("getVelocity", double.class, double.class); v.setAccessible(true); out.append(",\n\"velocity\":["); for(int d=20;d<=60;d++)out.append(d>20?",":"").append("["+d+","+n((Double)v.invoke(null,(double)d,Math.PI))+"]"); out.append("]\n}\n");
    try(Writer w=new OutputStreamWriter(new FileOutputStream(a[0]),"UTF-8")){ w.write(out.toString()); } System.out.println("ok "+out.length()); }
}
