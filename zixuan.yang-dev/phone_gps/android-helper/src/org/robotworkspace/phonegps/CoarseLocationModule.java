package org.robotworkspace.phonegps;

import android.content.Context;
import android.location.Location;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import org.json.JSONObject;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.HashMap;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/** Optional visual-context module. Never starts navigation or issues motion. */
final class CoarseLocationModule {
    private static final Map<String,CoarseLocationProvider.Factory> FACTORIES=new HashMap<String,CoarseLocationProvider.Factory>();
    static { registerProvider("system",new CoarseLocationProvider.Factory(){
        public CoarseLocationProvider create(Context context){return new SystemCoarseLocationProvider(context);}
    }); }
    static synchronized void registerProvider(String id,CoarseLocationProvider.Factory factory) {
        if(id==null||!id.matches("[a-z][a-z0-9_]{0,39}")||"ip".equals(id)||factory==null||FACTORIES.containsKey(id))
            throw new IllegalArgumentException("Invalid or duplicate coarse provider");
        FACTORIES.put(id,factory);
    }
    static synchronized boolean hasProvider(String id) { return FACTORIES.containsKey(id); }
    static final class Config {
        boolean enabled=true;String provider="system";long maxAge=30000;double maxAccuracy=200,ratio=3;
        static Config parse(JSONObject value) throws Exception {
            Config c=new Config();if(value==null)return c;
            if(value.has("enabled")) { Object b=value.get("enabled");if(!(b instanceof Boolean))throw new Exception();c.enabled=(Boolean)b; }
            if(value.has("provider")) { Object p=value.get("provider");if(!(p instanceof String)||!((String)p).matches("[a-z][a-z0-9_]{0,39}"))throw new Exception();c.provider=(String)p; }
            if(value.has("max_location_age_ms"))c.maxAge=(long)numeric(value.get("max_location_age_ms"),1000,30000,true);
            if(value.has("max_accuracy_m"))c.maxAccuracy=numeric(value.get("max_accuracy_m"),1,200,false);
            if(value.has("bearing_min_distance_accuracy_ratio"))c.ratio=numeric(value.get("bearing_min_distance_accuracy_ratio"),3,20,false);
            return c;
        }
        private static double numeric(Object value,double min,double max,boolean integer) throws Exception {
            if(!(value instanceof Number))throw new Exception();double n=((Number)value).doubleValue();
            if(!RouteModel.finite(n)||n<min||n>max||(integer&&n!=Math.rint(n)))throw new Exception();return n;
        }
        JSONObject json() throws Exception { return new JSONObject().put("enabled",enabled).put("provider",provider)
                .put("max_location_age_ms",maxAge).put("max_accuracy_m",maxAccuracy)
                .put("bearing_min_distance_accuracy_ratio",ratio); }
    }
    private final Context context;private final AmapClient api;private final File configFile;
    private final Handler main=new Handler(Looper.getMainLooper());
    private final ExecutorService worker=Executors.newSingleThreadExecutor();
    private Config config=new Config();private CoarseLocationProvider provider;
    private String configIdentity="",moduleState="waiting_location";
    private Location convertedFix;private AmapClient.Point mapped;
    private volatile long generation;private long seq,nextConversion;
    private boolean destroyed,busy;
    private Future<?> inflight;

    CoarseLocationModule(Context context,AmapClient api) {
        this.context=context;this.api=api;configFile=new File(context.getFilesDir(),"coarse_location_config.json");reloadConfig();
    }
    void configure(boolean enabled,String id) throws Exception {
        if(!hasProvider(id))throw new IllegalArgumentException("Unsupported coarse provider");
        Config next=Config.parse(config.json());next.enabled=enabled;next.provider=id;
        writeAtomic(configFile,next.json().toString());reloadConfig();
    }
    void reloadConfig() {
        if(destroyed)return;
        try {
            Config next=Config.parse(configFile.exists()?new JSONObject(read(configFile)):null);
            String identity=next.json().toString();
            if(identity.equals(configIdentity)&&provider!=null
                    &&!"permission_denied".equals(provider.state())&&!"provider_unavailable".equals(provider.state()))return;
            generation++;if(inflight!=null)inflight.cancel(true);inflight=null;
            busy=false;nextConversion=0;convertedFix=null;mapped=null;
            if(provider!=null)try{provider.stop();}catch(Exception ignored){}provider=null;
            config=next;configIdentity=identity;
            if(!config.enabled){moduleState="disabled";return;}
            CoarseLocationProvider.Factory factory;
            synchronized(CoarseLocationModule.class){factory=FACTORIES.get(config.provider);}
            if(factory==null){moduleState="unsupported_provider";return;}
            provider=factory.create(context);
            if(provider==null||!config.provider.equals(provider.id()))throw new Exception();
            provider.start();moduleState=provider.state();
        }catch(Exception invalid){
            generation++;if(inflight!=null)inflight.cancel(true);inflight=null;
            busy=false;convertedFix=null;mapped=null;
            if(provider!=null)try{provider.stop();}catch(Exception ignored){}provider=null;moduleState="error";
        }
    }
    JSONObject snapshot(AmapClient.Point target,String targetName) throws Exception {
        long now=SystemClock.elapsedRealtime();
        JSONObject result=new JSONObject().put("schema_version",1).put("source","phone_coarse_location")
                .put("enabled",config.enabled&&!destroyed).put("provider_id",config.provider)
                .put("seq",++seq).put("updated_at_unix_ms",System.currentTimeMillis()).put("updated_elapsed_realtime_ms",now)
                .put("reference_only",true).put("navigable",false).put("usable_for_visual_context",false)
                .put("location",JSONObject.NULL).put("map_location",JSONObject.NULL).put("target_reference",JSONObject.NULL)
                .put("target",target==null?JSONObject.NULL:target.json("gcj02").put("name",RouteStore.cleanText(targetName==null?"":targetName.substring(0,Math.min(256,targetName.length())),256)))
                .put("limits",new JSONObject().put("max_location_age_ms",config.maxAge).put("max_accuracy_m",config.maxAccuracy)
                        .put("bearing_min_distance_accuracy_ratio",config.ratio));
        if(!config.enabled||destroyed)return result.put("state","disabled");
        if(provider==null)return result.put("state",moduleState);
        Location candidate;
        try{candidate=provider.latest(now,config.maxAge,config.maxAccuracy);moduleState=provider.state();}
        catch(Exception failure){return result.put("state","error");}
        if("permission_denied".equals(moduleState)||"provider_unavailable".equals(moduleState)){
            convertedFix=null;mapped=null;
            if(candidate==null)return result.put("state",moduleState);
        }
        boolean goodCandidate=CoarseLocationPolicy.usable(candidate,now,config.maxAge,config.maxAccuracy);
        if(goodCandidate)requestConversion(candidate,now);
        // Reuse a recent matching pair while a newer sample is being converted.
        // Both ages refer to that same older fix, never a new raw + old map fix.
        boolean goodPair=mapped!=null&&CoarseLocationPolicy.usable(convertedFix,now,config.maxAge,config.maxAccuracy);
        Location displayed=goodPair?convertedFix:candidate;
        String issue=CoarseLocationPolicy.issue(displayed,now,config.maxAge,config.maxAccuracy);
        if(displayed==null&&("permission_denied".equals(moduleState)||"provider_unavailable".equals(moduleState)))issue=moduleState;
        result.put("state",issue);
        if(!"ready".equals(issue))return result;
        long fixMs=displayed.getElapsedRealtimeNanos()/1000000L;
        result.put("usable_for_visual_context",true).put("location",new AmapClient.Point(displayed.getLongitude(),displayed.getLatitude()).json("wgs84")
                .put("provider",displayed.getProvider()).put("accuracy_m",displayed.getAccuracy()).put("age_ms",now-fixMs)
                .put("fix_elapsed_realtime_ms",fixMs).put("is_mock",false));
        if(goodPair){
            result.put("map_location",mapped.json("gcj02").put("age_ms",now-fixMs).put("source_fix_elapsed_realtime_ms",fixMs));
            if(target!=null)result.put("target_reference",CoarseLocationPolicy.reference(mapped,target,displayed.getAccuracy(),config.ratio));
        }
        return result;
    }
    /** Shared raw network fix for explicit network/auto reads; never changes configuration. */
    Location latestRawNetworkLocation() {
        if (!config.enabled || destroyed || provider == null) return null;
        long now = SystemClock.elapsedRealtime();
        try {
            Location value = provider instanceof SystemCoarseLocationProvider
                    ? ((SystemCoarseLocationProvider) provider).latestNetwork(now, config.maxAge, config.maxAccuracy)
                    : provider.latest(now, config.maxAge, config.maxAccuracy);
            return value != null && "network".equals(value.getProvider())
                    && CoarseLocationPolicy.usable(value, now, config.maxAge, config.maxAccuracy) ? new Location(value) : null;
        } catch (Exception unavailable) { return null; }
    }
    boolean rawStreamActive() {
        if (!config.enabled || destroyed || provider == null) return false;
        String state = provider.state();
        return !"permission_denied".equals(state) && !"provider_unavailable".equals(state) && !"error".equals(state);
    }
    private void requestConversion(final Location value,long now) {
        if(busy||now<nextConversion||destroyed||!config.enabled)return;
        if(convertedFix!=null&&mapped!=null&&convertedFix.getElapsedRealtimeNanos()==value.getElapsedRealtimeNanos())return;
        busy=true;nextConversion=now+5000;
        final long token=generation;final Location sample=new Location(value);
        inflight=worker.submit(new Runnable(){public void run(){
            try {
                final AmapClient.Point converted=api.convert("",new AmapClient.Point(sample.getLongitude(),sample.getLatitude()));
                main.post(new Runnable(){public void run(){
                    if(destroyed||token!=generation)return;busy=false;inflight=null;
                    if(CoarseLocationPolicy.usable(sample,SystemClock.elapsedRealtime(),config.maxAge,config.maxAccuracy)){
                        convertedFix=sample;mapped=converted;
                    }
                }});
            }catch(Exception ignored){main.post(new Runnable(){public void run(){if(!destroyed&&token==generation){busy=false;inflight=null;}}});}
        }});
    }
    void destroy(){
        if(destroyed)return;destroyed=true;generation++;
        if(provider!=null)try{provider.stop();}catch(Exception ignored){}provider=null;
        convertedFix=null;mapped=null;worker.shutdownNow();
    }
    private static String read(File file) throws Exception {
        if(file.length()>16384)throw new Exception();FileInputStream in=new FileInputStream(file);
        try{ByteArrayOutputStream out=new ByteArrayOutputStream();byte[] b=new byte[1024];int n;
            while((n=in.read(b))!=-1){if(out.size()+n>16384)throw new Exception();out.write(b,0,n);}return out.toString("UTF-8");
        }finally{in.close();}
    }
    private static void writeAtomic(File file,String json) throws Exception {
        File temp=File.createTempFile(".coarse-",".tmp",file.getParentFile());
        try{FileOutputStream out=new FileOutputStream(temp);try{out.write(json.getBytes("UTF-8"));out.flush();out.getFD().sync();}finally{out.close();}
            if(!temp.renameTo(file))throw new Exception();
        }finally{if(temp.exists())temp.delete();}
    }
}
