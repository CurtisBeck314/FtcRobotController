package org.firstinspires.ftc.teamcode.telemetry;

import android.content.Context;

import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.robotcore.internal.webserver.WebHandler;
import org.firstinspires.ftc.teamcode.Settings;

import java.io.ByteArrayInputStream;
import java.io.File;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import fi.iki.elonen.NanoHTTPD;

/**
 * Adds our live page to the web server that every Control Hub already runs (the one that shows
 * the Manage page on port 8080). The robot app finds this by itself when it starts, because of
 * the @WebHandlerRegistrar line. You never need to call it or change it.
 */
public final class LiveWebHook {

    @WebHandlerRegistrar
    public static void addPages(Context context, WebHandlerManager manager) {
        if (!Settings.isLiveViewAllowed()) return; // at an event, these pages don't even exist
        LivePages pages = new LivePages(new File(AppUtil.FIRST_FOLDER, "livedata"));
        String[] addresses = {
                "/live/about", "/live/now", "/live/rows", "/live/loop", "/live/logs", "/live/log",
                "/live/settings", "/live/set",
                "/live/programs", "/live/run", "/live/keep", "/live/stop"
        };
        for (String address : addresses) {
            manager.register(address, session -> {
                LivePages.Answer answer =
                        pages.answer(address, questions(session), isAsk(session));
                NanoHTTPD.Response response = NanoHTTPD.newFixedLengthResponse(
                        status(answer.status), answer.type,
                        new ByteArrayInputStream(answer.body), answer.body.length);
                response.addHeader("Cache-Control", "no-store");
                return response;
            });
        }
        // The two pages are files in TeamCode/src/main/assets/live
        WebHandler charts = page(context, "live/index.html");
        manager.register("/live", charts);
        manager.register("/live/", charts);
        manager.register("/live/tune", page(context, "live/tune.html"));
    }

    private static WebHandler page(Context context, String file) {
        return session -> NanoHTTPD.newChunkedResponse(
                NanoHTTPD.Response.Status.OK, "text/html", context.getAssets().open(file));
    }

    /**
     * True when somebody asks the robot to do something. Our own page and laptop tool put
     * "X-Live: yes" on those. Browsers don't let other web pages do that, so clicking around on
     * the internet can't start the robot. It isn't a password: anybody on the robot's Wi-Fi who
     * reads this file could send it, so don't give out the Wi-Fi password.
     */
    private static boolean isAsk(NanoHTTPD.IHTTPSession session) {
        return session.getMethod() == NanoHTTPD.Method.POST
                && "yes".equals(session.getHeaders().get("x-live"));
    }

    /** The part of the address after the question mark, such as ?after=100 */
    private static Map<String, String> questions(NanoHTTPD.IHTTPSession session) {
        Map<String, String> out = new HashMap<>();
        for (Map.Entry<String, List<String>> entry : session.getParameters().entrySet()) {
            if (!entry.getValue().isEmpty()) out.put(entry.getKey(), entry.getValue().get(0));
        }
        return out;
    }

    private static NanoHTTPD.Response.IStatus status(int code) {
        for (NanoHTTPD.Response.Status status : NanoHTTPD.Response.Status.values()) {
            if (status.getRequestStatus() == code) return status;
        }
        return NanoHTTPD.Response.Status.INTERNAL_ERROR;
    }

    private LiveWebHook() {}
}
