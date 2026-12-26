// SPDX-License-Identifier: MIT
/* On the device, as root or shell: CLASSPATH=nav.dex app_process / Nav SECONDS  - counts raw measurements and navigation messages that apps get from Android's location service */
import android.content.Context;
import android.location.*;
import android.os.*;
import java.util.*;
public class Nav {
	public static void main(String[] a) throws Exception {
		int seconds = Integer.parseInt(a[0]);
		Looper.prepareMainLooper();
		Class<?> at = Class.forName("android.app.ActivityThread");
		Object t = at.getMethod("systemMain").invoke(null);
		Context c = ((Context) at.getMethod("getSystemContext").invoke(t)).createPackageContext("com.android.shell", 0);
		LocationManager m = c.getSystemService(LocationManager.class);
		Map<String, Integer> n = new TreeMap<>();
		int[] k = new int[3];
		java.util.concurrent.Executor e = Runnable::run;
		System.out.println("navigation messages: " + m.registerGnssNavigationMessageCallback(e, new GnssNavigationMessage.Callback() {
			public void onGnssNavigationMessageReceived(GnssNavigationMessage x) {
				k[0]++;
				n.merge(String.format("type %x satellite %d page %d.%d: %d bytes, status", x.getType(), x.getSvid(), x.getMessageId(), x.getSubmessageId(), x.getData().length) + x.getStatus(), 1, Integer::sum);
			}
		}));
		System.out.println("measurements: " + m.registerGnssMeasurementsCallback(e, new GnssMeasurementsEvent.Callback() {
			public void onGnssMeasurementsReceived(GnssMeasurementsEvent x) { k[1]++; k[2] = Math.max(k[2], x.getMeasurements().size()); }
		}));
		m.requestLocationUpdates("gps", 1000, 0f, e, l -> { });
		new Handler(Looper.myLooper()).postDelayed(() -> {
			System.out.println(k[1] + " events with measurements, up to " + k[2] + " satellites; " + k[0] + " navigation messages");
			n.forEach((s, i) -> System.out.println("  " + s + " x" + i));
			System.exit(0);
		}, seconds * 1000L);
		Looper.loop();
	}
}
