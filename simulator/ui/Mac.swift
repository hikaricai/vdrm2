import AppKit
import WebKit
import UniformTypeIdentifiers

final class Lab: NSObject, NSApplicationDelegate, WKScriptMessageHandler, WKUIDelegate {
    var window: NSWindow!
    var web: WKWebView!
    func applicationDidFinishLaunching(_ notification: Notification) {
        let config = WKWebViewConfiguration()
        config.websiteDataStore = .nonPersistent()
        config.userContentController.add(self, name: "save")
        web = WKWebView(frame: .zero, configuration: config)
        web.uiDelegate = self
        window = NSWindow(contentRect: NSRect(x: 0,y: 0,width: 1160,height: 815),
                          styleMask: [.titled,.resizable,.closable,.miniaturizable], backing: .buffered, defer: false)
        window.title = "双反射扫掠显示实验台"
        window.contentView = web
        let file = Bundle.main.url(forResource: "index", withExtension: "html")!
        web.loadFileURL(file, allowingReadAccessTo: file.deletingLastPathComponent())
        window.center(); window.makeKeyAndOrderFront(nil); NSApp.activate(ignoringOtherApps: true)
        if CommandLine.arguments.contains("--smoke") { check(80) }
    }
    func check(_ retries: Int) {
        DispatchQueue.main.asyncAfter(deadline: .now()+0.25) {
            self.web.evaluateJavaScript("""
                (()=>{if(!document.body.dataset.ready)return null;
                const a=output(0);document.getElementById('next').click();const b=output(0);
                const g=document.getElementById('gap'),before=output(1);
                g.value='46.237';g.dispatchEvent(new Event('change'));
                const changed=before!==output(1);g.value='70';g.dispatchEvent(new Event('change'));
                const sz=document.getElementById('size'), initial=sz.value;
                sz.value='55';sz.dispatchEvent(new Event('change'));const scaled=output(1)!==before;
                sz.value=initial;sz.dispatchEvent(new Event('change'));
                return {ok:a!==b && count===1440 && scaled && changed && before===output(1) && before.includes('eye_mask'),
                frame:document.getElementById('frame').value,svg:b.includes('led-pixels')};})()
                """) { value, error in
                if let result = value as? [String:Any] {
                    print(result); exit((result["ok"] as? Bool == true && result["svg"] as? Bool == true) ? 0 : 1)
                } else if retries>0 {self.check(retries-1)}
                else { print(error?.localizedDescription ?? "WebKit model did not start"); exit(1) }
            }
        }
    }
    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
    func webView(_ webView: WKWebView, runOpenPanelWith parameters: WKOpenPanelParameters,
                 initiatedByFrame frame: WKFrameInfo, completionHandler: @escaping ([URL]?) -> Void) {
        let p=NSOpenPanel()
        p.allowedContentTypes=["obj","stl"].compactMap { UTType(filenameExtension: $0) }; p.canChooseDirectories=false
        p.beginSheetModal(for: window) { result in completionHandler(result == .OK ? p.urls : nil) }
    }
    func userContentController(_ controller: WKUserContentController, didReceive message: WKScriptMessage) {
        guard let item=message.body as? [String:String], let data=item["data"], let name=item["name"] else {return}
        let panel=NSSavePanel(); panel.nameFieldStringValue=name
        panel.beginSheetModal(for:window) { response in
            if response == .OK, let url=panel.url {
                do { try data.write(to:url,atomically:true,encoding:.utf8) }
                catch { NSApp.presentError(error) }
            }
        }
    }
}
let app=NSApplication.shared, lab=Lab()
app.setActivationPolicy(.regular); app.delegate=lab; app.run()
