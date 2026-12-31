import SwiftUI

/// View for the navigation settings
struct SettingsNavigationView: View {
    // MARK: Properties
    
    /// The scene phase of the environment
    @Environment(\.scenePhase) private var scenePhase
    
    
    /// If the perspective view should be used during routing
    @State var hasPerspectiveViewWhileRouting: Bool = true
    
    
    /// If auto zoom should be used during routing
    @State var hasAutoZoomWhileRouting: Bool = true
    
    
    /// If voice guidance should be provided during routing
    @State var shouldProvideVoiceRouting: Bool = true
    
    
    /// The selected language for voice guidance during routing
    @State var selectedLanguageForVoiceRouting: Settings.VoiceRoutingLanguage.ID? = nil
    
    
    /// If street names should be announced in the voice guidance during routing
    @State var shouldAnnounceStreetnamesWhileVoiceRouting: Bool = false
    
    
    /// The selected announcement of speed traps in the voice guidance during routing
    @State var selectedAnnouncingSpeedTrapsWhileVoiceRouting: Settings.AnnouncingSpeedTrapsWhileVoiceRouting = .never
    
    
    /// If toll roads should be avoided during routing
    @State var shouldAvoidTollRoadsWhileRouting: Bool = false
    
    
    /// If unpaved roads should be avoided during routing
    @State var shouldAvoidUnpavedRoadsWhileRouting: Bool = false
    
    
    /// If paved roads should be avoided during routing
    @State var shouldAvoidPavedRoadsWhileRouting: Bool = false
    
    
    /// If ferries should be avoided during routing
    @State var shouldAvoidFerriesWhileRouting: Bool = false
    
    
    /// If motorways should be avoided during routing
    @State var shouldAvoidMotorwaysWhileRouting: Bool = false
    
    
    /// If steps should be avoided during routing
    @State var shouldAvoidStepsWhileRouting: Bool = false
    
    
    /// A date for forcing a refresh of the view
    @State var forceRefreshDate: Date = Date.now
    
    
    /// If live traffic data should be used
    @State var hasLiveTraffic: Bool = false
    
    
    /// If a faster route found with live traffic should be taken without asking
    @State var shouldSwitchToFasterRoutesAutomatically: Bool = false
    
    
    /// The url of the live traffic data server
    @State var liveTrafficServerUrlString: String = ""
    
    
    /// If the entered live traffic data server url was rejected
    @State var isLiveTrafficServerUrlInvalid: Bool = false
    
    
    /// If the live traffic data server url field is being edited
    @FocusState private var isLiveTrafficServerUrlFocused: Bool
    
    
    /// The actual view
    var body: some View {
        List {
            Section {
                Toggle("pref_map_3d_title", isOn: $hasPerspectiveViewWhileRouting)
                    .tint(.accent)
                
                Toggle("pref_map_auto_zoom", isOn: $hasAutoZoomWhileRouting)
                    .tint(.accent)
            }
            
            Section {
                Toggle("pref_tts_enable_title", isOn: $shouldProvideVoiceRouting)
                    .tint(.accent)
                
                if shouldProvideVoiceRouting {
                    Picker(selection: $selectedLanguageForVoiceRouting) {
                        ForEach(Settings.availableLanguagesForVoiceRouting) { languageForVoiceRouting in
                            Text(languageForVoiceRouting.localizedName)
                                .tag(languageForVoiceRouting.id)
                        }
                    } label: {
                        Text("pref_tts_language_title")
                    }
                    
                    HStack {
                        VStack(alignment: .leading) {
                            Text("voice")
                            
                            if #available(iOS 26, *) {
                                Text("voice_explanation")
                                    .font(.footnote)
                                    .foregroundStyle(.secondary)
                            } else {
                                Text("voice_explanation_before_version26")
                                    .font(.footnote)
                                    .foregroundStyle(.secondary)
                            }
                        }
                        
                        Spacer()
                        
                        Text(Settings.voiceForVoiceRouting ?? "unknown")
                            .foregroundStyle(.secondary)
                            .id(UUID())
                    }
                    
                    Toggle(isOn: $shouldAnnounceStreetnamesWhileVoiceRouting) {
                        VStack(alignment: .leading) {
                            Text("pref_tts_street_names_title")
                            
                            Text("pref_tts_street_names_description")
                                .font(.footnote)
                                .foregroundStyle(.secondary)
                        }
                    }
                    .tint(.accent)
                    
                    Picker(selection: $selectedAnnouncingSpeedTrapsWhileVoiceRouting) {
                        ForEach(Settings.AnnouncingSpeedTrapsWhileVoiceRouting.allCases) { announcingSpeedTrapsWhileVoiceRouting in
                            Text(announcingSpeedTrapsWhileVoiceRouting.description)
                        }
                    } label: {
                        Text("speedcams_alert_title")
                    }
                }
            } header: {
                HStack(spacing: 4) {
                    Image(systemName: "speaker.wave.2")
                        .imageScale(.small)
                    
                    Text("pref_tts_title")
                }
            } footer: {
                if shouldProvideVoiceRouting {
                    Button {
                        Settings.playVoiceRoutingTest()
                    } label: {
                        Text("pref_tts_test_voice_title")
                            .bold()
                            .lineLimit(1)
                            .padding(4)
                            .frame(maxWidth: .infinity)
                    }
                    .buttonStyle(BorderedButtonStyle())
                    .foregroundStyle(.alternativeAccent)
                    .padding([.top, .bottom])
                    .listRowInsets(.init(top: 0, leading: 0, bottom: 0, trailing: 0))
                }
            }
            .id(forceRefreshDate)
            
            Section {
                Toggle(isOn: $shouldAvoidTollRoadsWhileRouting) {
                    Label {
                        Text("avoid_tolls")
                    } icon: {
                        Image(shouldAvoidTollRoadsWhileRouting ? "tolls.slash" : "tolls")
                            .foregroundStyle(.secondary)
                    }
                }
                .tint(.accent)
                
                Toggle(isOn: $shouldAvoidUnpavedRoadsWhileRouting) {
                    Label {
                        Text("avoid_unpaved")
                    } icon: {
                        Image(shouldAvoidUnpavedRoadsWhileRouting ? "unpaved.slash" : "unpaved")
                            .foregroundStyle(.secondary)
                    }
                }
                .tint(.accent)
                .disabled(shouldAvoidPavedRoadsWhileRouting)
                
                Toggle(isOn: $shouldAvoidPavedRoadsWhileRouting) {
                    Label {
                        Text("avoid_paved")
                    } icon: {
                        Image(shouldAvoidPavedRoadsWhileRouting ? "paved.slash" : "paved")
                            .foregroundStyle(.secondary)
                    }
                }
                .tint(.accent)
                .disabled(shouldAvoidUnpavedRoadsWhileRouting)
                
                Toggle(isOn: $shouldAvoidMotorwaysWhileRouting) {
                    Label {
                        Text("avoid_motorways")
                    } icon: {
                        Image(shouldAvoidMotorwaysWhileRouting ? "motorways.slash" : "motorways")
                            .foregroundStyle(.secondary)
                    }
                }
                .tint(.accent)
                
                Toggle(isOn: $shouldAvoidFerriesWhileRouting) {
                    Label {
                        Text("avoid_ferry")
                    } icon: {
                        Image(shouldAvoidFerriesWhileRouting ? "ferries.slash" : "ferries")
                            .foregroundStyle(.secondary)
                    }
                }
                .tint(.accent)
                
                Toggle(isOn: $shouldAvoidStepsWhileRouting) {
                    Label {
                        Text("avoid_steps")
                    } icon: {
                        Image(shouldAvoidStepsWhileRouting ? "steps.slash" : "steps")
                            .foregroundStyle(.secondary)
                    }
                }
                .tint(.accent)
            } header: {
                HStack(spacing: 4) {
                    Image(systemName: "slider.horizontal.3")
                        .imageScale(.small)
                    
                    Text("driving_options_title")
                }
            }
            
            Section {
                Toggle(isOn: $hasLiveTraffic) {
                    VStack(alignment: .leading) {
                        Text("traffic_http_enabled")
                        
                        Text("traffic_http_enabled_description")
                            .font(.footnote)
                            .foregroundStyle(.secondary)
                    }
                }
                .tint(.accent)
                
                VStack(alignment: .leading) {
                    TextField("traffic_http_url", text: $liveTrafficServerUrlString, prompt: Text("traffic_http_url_not_set"))
                        .keyboardType(.URL)
                        .textContentType(.URL)
                        .textInputAutocapitalization(.never)
                        .autocorrectionDisabled()
                        .submitLabel(.done)
                        .focused($isLiveTrafficServerUrlFocused)
                        .onSubmit {
                            commitLiveTrafficServerUrl()
                        }
                        .tint(.accent)
                    
                    if isLiveTrafficServerUrlInvalid {
                        Text("traffic_http_url_invalid")
                            .font(.footnote)
                            .foregroundStyle(.red)
                    }
                }
                
                Toggle(isOn: $shouldSwitchToFasterRoutesAutomatically) {
                    VStack(alignment: .leading) {
                        Text("pref_faster_route_auto_title")
                        
                        Text("pref_faster_route_auto_description")
                            .font(.footnote)
                            .foregroundStyle(.secondary)
                    }
                }
                .tint(.accent)
            } header: {
                Text("traffic_http")
            }
        }
        .accentColor(.accent)
        .navigationViewStyle(StackNavigationViewStyle())
        .navigationTitle("prefs_group_route")
        .onAppear {
            hasPerspectiveViewWhileRouting = Settings.hasPerspectiveViewWhileRouting
            hasAutoZoomWhileRouting = Settings.hasAutoZoomWhileRouting
            shouldProvideVoiceRouting = Settings.shouldProvideVoiceRouting
            selectedLanguageForVoiceRouting = Settings.languageForVoiceRouting
            shouldAnnounceStreetnamesWhileVoiceRouting = Settings.shouldAnnounceStreetnamesWhileVoiceRouting
            selectedAnnouncingSpeedTrapsWhileVoiceRouting = Settings.announcingSpeedTrapsWhileVoiceRouting
            shouldAvoidTollRoadsWhileRouting = Settings.shouldAvoidTollRoadsWhileRouting
            shouldAvoidUnpavedRoadsWhileRouting = Settings.shouldAvoidUnpavedRoadsWhileRouting
            shouldAvoidPavedRoadsWhileRouting = Settings.shouldAvoidPavedRoadsWhileRouting
            shouldAvoidFerriesWhileRouting = Settings.shouldAvoidFerriesWhileRouting
            shouldAvoidMotorwaysWhileRouting = Settings.shouldAvoidMotorwaysWhileRouting
            shouldAvoidStepsWhileRouting = Settings.shouldAvoidStepsWhileRouting
            hasLiveTraffic = Settings.hasLiveTraffic
            liveTrafficServerUrlString = Settings.liveTrafficServerUrl?.absoluteString ?? ""
            shouldSwitchToFasterRoutesAutomatically = Settings.shouldSwitchToFasterRoutesAutomatically
        }
        .onDisappear {
            commitLiveTrafficServerUrl()
        }
        .onChange(of: scenePhase) { _ in
            forceRefreshDate = Date.now
        }
        .onChange(of: hasPerspectiveViewWhileRouting) { changedHasPerspectiveViewWhileRouting in
            Settings.hasPerspectiveViewWhileRouting = changedHasPerspectiveViewWhileRouting
        }
        .onChange(of: hasAutoZoomWhileRouting) { changedHasAutoZoomWhileRouting in
            Settings.hasAutoZoomWhileRouting = changedHasAutoZoomWhileRouting
        }
        .onChange(of: shouldProvideVoiceRouting) { changedShouldProvideVoiceRouting in
            Settings.shouldProvideVoiceRouting = changedShouldProvideVoiceRouting
        }
        .onChange(of: selectedLanguageForVoiceRouting) { changedSelectedLanguageForVoiceRouting in
            if let changedSelectedLanguageForVoiceRouting {
                Settings.languageForVoiceRouting = changedSelectedLanguageForVoiceRouting
            }
        }
        .onChange(of: shouldAnnounceStreetnamesWhileVoiceRouting) { changedShouldAnnounceStreetnamesWhileVoiceRouting in
            Settings.shouldAnnounceStreetnamesWhileVoiceRouting = changedShouldAnnounceStreetnamesWhileVoiceRouting
        }
        .onChange(of: selectedAnnouncingSpeedTrapsWhileVoiceRouting) { changedSelectedAnnouncingSpeedTrapsWhileVoiceRouting in
            Settings.announcingSpeedTrapsWhileVoiceRouting = changedSelectedAnnouncingSpeedTrapsWhileVoiceRouting
        }
        .onChange(of: shouldAvoidTollRoadsWhileRouting) { changedShouldAvoidTollRoadsWhileRouting in
            Settings.shouldAvoidTollRoadsWhileRouting = changedShouldAvoidTollRoadsWhileRouting
        }
        .onChange(of: shouldAvoidUnpavedRoadsWhileRouting) { changedShouldAvoidUnpavedRoadsWhileRouting in
            Settings.shouldAvoidUnpavedRoadsWhileRouting = changedShouldAvoidUnpavedRoadsWhileRouting
            if changedShouldAvoidUnpavedRoadsWhileRouting {
                shouldAvoidPavedRoadsWhileRouting = false
            }
        }
        .onChange(of: shouldAvoidPavedRoadsWhileRouting) { changedShouldAvoidPavedRoadsWhileRouting in
            Settings.shouldAvoidPavedRoadsWhileRouting = changedShouldAvoidPavedRoadsWhileRouting
            if changedShouldAvoidPavedRoadsWhileRouting {
                shouldAvoidUnpavedRoadsWhileRouting = false
            }
        }
        .onChange(of: shouldAvoidFerriesWhileRouting) { changedShouldAvoidFerriesWhileRouting in
            Settings.shouldAvoidFerriesWhileRouting = changedShouldAvoidFerriesWhileRouting
        }
        .onChange(of: shouldAvoidMotorwaysWhileRouting) { changedShouldAvoidMotorwaysWhileRouting in
            Settings.shouldAvoidMotorwaysWhileRouting = changedShouldAvoidMotorwaysWhileRouting
        }
        .onChange(of: shouldAvoidStepsWhileRouting) { changedShouldAvoidStepsWhileRouting in
            Settings.shouldAvoidStepsWhileRouting = changedShouldAvoidStepsWhileRouting
        }
        .onChange(of: hasLiveTraffic) { changedHasLiveTraffic in
            // Setting it restarts the traffic source: not when onAppear loads the saved value.
            if changedHasLiveTraffic != Settings.hasLiveTraffic {
                Settings.hasLiveTraffic = changedHasLiveTraffic
            }
        }
        .onChange(of: shouldSwitchToFasterRoutesAutomatically) { changedShouldSwitchToFasterRoutesAutomatically in
            Settings.shouldSwitchToFasterRoutesAutomatically = changedShouldSwitchToFasterRoutesAutomatically
        }
        .onChange(of: liveTrafficServerUrlString) { _ in
            isLiveTrafficServerUrlInvalid = false
        }
        .onChange(of: isLiveTrafficServerUrlFocused) { changedIsLiveTrafficServerUrlFocused in
            if !changedIsLiveTrafficServerUrlFocused {
                commitLiveTrafficServerUrl()
            }
        }
    }
    
    
    // MARK: Methods
    
    /// Save the entered live traffic data server url, if it is valid and changed
    ///
    /// Called when editing ends rather than on every keystroke: saving restarts the traffic source.
    private func commitLiveTrafficServerUrl() {
        let trimmedLiveTrafficServerUrlString = liveTrafficServerUrlString.trimmingCharacters(in: .whitespacesAndNewlines)
        let savedLiveTrafficServerUrlString = Settings.liveTrafficServerUrl?.absoluteString ?? ""
        if trimmedLiveTrafficServerUrlString.isEmpty {
            isLiveTrafficServerUrlInvalid = false
            if !savedLiveTrafficServerUrlString.isEmpty {
                Settings.liveTrafficServerUrl = nil
            }
        } else if Settings.isValidLiveTrafficServerUrl(trimmedLiveTrafficServerUrlString), let changedLiveTrafficServerUrl = URL(string: trimmedLiveTrafficServerUrlString) {
            // Only https:// traffic servers are accepted (requests reveal the user's area of interest).
            isLiveTrafficServerUrlInvalid = false
            if trimmedLiveTrafficServerUrlString != savedLiveTrafficServerUrlString {
                Settings.liveTrafficServerUrl = changedLiveTrafficServerUrl
            }
        } else {
            // Keep what was typed so it can be corrected; the saved url stays in use.
            isLiveTrafficServerUrlInvalid = true
            return
        }
        if liveTrafficServerUrlString != trimmedLiveTrafficServerUrlString {
            liveTrafficServerUrlString = trimmedLiveTrafficServerUrlString
        }
    }
}
