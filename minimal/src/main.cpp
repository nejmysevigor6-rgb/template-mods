#include <Geode/Geode.hpp>
#include <Geode/modify/PauseLayer.hpp>
#include <Geode/modify/PlayLayer.hpp>
#include <Geode/utils/async.hpp>
#include <matjson.hpp>
#include <fstream>
#include <vector>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

using namespace geode::prelude;

struct MacroAction {
    double time = 0.0;
    int player = 1;
    bool down = true;
};

struct ClickWindowResult {
    size_t index = 0;
    double nominalTime = 0.0;
    double minTime = 0.0;
    double maxTime = 0.0;
    double windowSec = 0.0;
    double hz = 0.0;
    double frames240 = 0.0;
};

struct PlayerSnapshot {
    CCPoint pos;
    double yVel = 0.0;
    double xVel = 0.0;
    bool upsideDown = false;
    bool isShip = false;
    bool isBall = false;
    bool isBird = false;
    bool isDart = false;
    bool isRobot = false;
    bool isSpider = false;
    bool isSwing = false;
    float speed = 0.9f;
    float size = 1.0f;
    bool onGround = false;
    float rotation = 0.0f;
    bool holding = false;

    static PlayerSnapshot capture(PlayerObject* p) {
        PlayerSnapshot s;
        if (!p) return s;
        s.pos = p->getPosition();
        s.yVel = p->m_yVelocity;
        s.xVel = p->m_platformerXVelocity;
        s.upsideDown = p->m_isUpsideDown;
        s.isShip = p->m_isShip;
        s.isBall = p->m_isBall;
        s.isBird = p->m_isBird;
        s.isDart = p->m_isDart;
        s.isRobot = p->m_isRobot;
        s.isSpider = p->m_isSpider;
        s.isSwing = p->m_isSwing;
        s.speed = p->m_playerSpeed;
        s.size = p->m_vehicleSize;
        s.onGround = p->m_isOnGround;
        s.rotation = p->getRotation();
        s.holding = p->m_isHolding;
        return s;
    }

    void restore(PlayerObject* p) const {
        if (!p) return;
        p->setPosition(pos);
        p->m_position = pos;
        p->m_yVelocity = yVel;
        p->m_platformerXVelocity = xVel;
        p->m_isUpsideDown = upsideDown;
        p->m_isShip = isShip;
        p->m_isBall = isBall;
        p->m_isBird = isBird;
        p->m_isDart = isDart;
        p->m_isRobot = isRobot;
        p->m_isSpider = isSpider;
        p->m_isSwing = isSwing;
        p->m_playerSpeed = speed;
        p->m_vehicleSize = size;
        p->m_isOnGround = onGround;
        p->setRotation(rotation);
        p->m_isHolding = holding;
        p->m_isDead = false;
    }
};

class CBFAnalyzer : public CCNode {
public:
    bool m_running = false;
    bool m_headless = false;
    std::vector<MacroAction> m_actions;
    std::vector<ClickWindowResult> m_results;
    size_t m_currentIndex = 0;
    PlayerSnapshot m_checkpointP1;
    PlayerSnapshot m_checkpointP2;
    double m_checkpointTime = 0.0;
    size_t m_checkpointActionPtr = 0;

    static CBFAnalyzer* get() {
        static CBFAnalyzer* instance = nullptr;
        if (!instance) {
            instance = new CBFAnalyzer();
            instance->retain();
        }
        return instance;
    }

    bool parseMacroFile(std::filesystem::path const& path) {
        m_actions.clear();
        auto contentRes = file::readString(path);
        if (!contentRes) return false;
        std::string text = contentRes.unwrap();

        auto jsonRes = matjson::parse(text);
        if (jsonRes) {
            auto root = jsonRes.unwrap();
            if (root.contains("inputs") && root["inputs"].isArray()) {
                for (auto const& item : root["inputs"].asArray().unwrap()) {
                    MacroAction act;
                    if (item.contains("time")) act.time = item["time"].asDouble().unwrapOr(0.0);
                    else if (item.contains("frame")) act.time = item["frame"].asDouble().unwrapOr(0.0) / 240.0;
                    act.player = item.contains("player") ? static_cast<int>(item["player"].asInt().unwrapOr(1)) : 1;
                    act.down = item.contains("down") ? item["down"].asBool().unwrapOr(true) : true;
                    m_actions.push_back(act);
                }
            }
        }

        if (m_actions.empty()) {
            std::istringstream iss(text);
            std::string line;
            while (std::getline(iss, line)) {
                if (line.empty() || line[0] == '#') continue;
                std::istringstream ls(line);
                double t = 0.0;
                int d = 1;
                int p = 1;
                if (ls >> t >> d) {
                    if (!(ls >> p)) p = 1;
                    if (t > 1000.0) t /= 240.0;
                    m_actions.push_back({t, p, d != 0});
                }
            }
        }

        std::sort(m_actions.begin(), m_actions.end(), [](auto const& a, auto const& b) {
            return a.time < b.time;
        });

        return !m_actions.empty();
    }

    bool testCandidate(PlayLayer* pl, size_t targetIdx, double candidateTime, double horizon) {
        if (!pl || !pl->m_player1) return false;

        m_checkpointP1.restore(pl->m_player1);
        if (pl->m_player2) m_checkpointP2.restore(pl->m_player2);
        pl->m_gameState.m_levelTime = m_checkpointTime;
        pl->m_isDead = false;

        double simTime = m_checkpointTime;
        double endTime = candidateTime + horizon;
        const double fixedDt = 1.0 / 240.0;

        size_t ptr = m_checkpointActionPtr;

        while (simTime < endTime && !pl->m_isDead) {
            double nextStep = std::min(simTime + fixedDt, endTime);

            while (ptr < m_actions.size()) {
                double actTime = (ptr == targetIdx) ? candidateTime : m_actions[ptr].time;
                if (actTime <= nextStep) {
                    double subDt = actTime - simTime;
                    if (subDt > 1e-16) {
                        pl->update(static_cast<float>(subDt));
                        simTime = actTime;
                        if (pl->m_isDead) return false;
                    }
                    PlayerObject* targetPlayer = (m_actions[ptr].player == 2 && pl->m_player2) ? pl->m_player2 : pl->m_player1;
                    if (m_actions[ptr].down) {
                        targetPlayer->pushButton(PlayerButton::Jump);
                    } else {
                        targetPlayer->releaseButton(PlayerButton::Jump);
                    }
                    ptr++;
                } else {
                    break;
                }
            }

            double remDt = nextStep - simTime;
            if (remDt > 1e-16) {
                pl->update(static_cast<float>(remDt));
                simTime = nextStep;
            }
        }

        return !pl->m_isDead;
    }

    void advanceBaseline(PlayLayer* pl, size_t upToIdx) {
        if (!pl || !pl->m_player1) return;
        const double fixedDt = 1.0 / 240.0;
        double targetTime = (upToIdx < m_actions.size()) ? std::max(0.0, m_actions[upToIdx].time - (1.0 / 240.0)) : m_checkpointTime;

        while (m_checkpointTime < targetTime && !pl->m_isDead) {
            double nextStep = std::min(m_checkpointTime + fixedDt, targetTime);
            while (m_checkpointActionPtr < upToIdx) {
                double actTime = m_actions[m_checkpointActionPtr].time;
                if (actTime <= nextStep) {
                    double subDt = actTime - m_checkpointTime;
                    if (subDt > 1e-16) {
                        pl->update(static_cast<float>(subDt));
                        m_checkpointTime = actTime;
                    }
                    PlayerObject* targetPlayer = (m_actions[m_checkpointActionPtr].player == 2 && pl->m_player2) ? pl->m_player2 : pl->m_player1;
                    if (m_actions[m_checkpointActionPtr].down) targetPlayer->pushButton(PlayerButton::Jump);
                    else targetPlayer->releaseButton(PlayerButton::Jump);
                    m_checkpointActionPtr++;
                } else {
                    break;
                }
            }
            double remDt = nextStep - m_checkpointTime;
            if (remDt > 1e-16) {
                pl->update(static_cast<float>(remDt));
                m_checkpointTime = nextStep;
            }
        }

        m_checkpointP1 = PlayerSnapshot::capture(pl->m_player1);
        if (pl->m_player2) m_checkpointP2 = PlayerSnapshot::capture(pl->m_player2);
    }

    void startAnalysis(PlayLayer* pl) {
        if (!pl || m_actions.empty()) return;
        pl->resetLevel();
        m_results.clear();
        m_currentIndex = 0;
        m_checkpointTime = 0.0;
        m_checkpointActionPtr = 0;
        m_checkpointP1 = PlayerSnapshot::capture(pl->m_player1);
        if (pl->m_player2) m_checkpointP2 = PlayerSnapshot::capture(pl->m_player2);
        m_running = true;
        m_headless = true;
        CCDirector::sharedDirector()->getScheduler()->scheduleSelector(
            schedule_selector(CBFAnalyzer::stepBatch), this, 0.0f, false
        );
    }

    void stepBatch(float) {
        auto pl = PlayLayer::get();
        if (!pl || !m_running || m_currentIndex >= m_actions.size()) {
            finishAnalysis();
            return;
        }

        const size_t batchSize = 12;
        size_t endBatch = std::min(m_currentIndex + batchSize, m_actions.size());

        for (; m_currentIndex < endBatch; ++m_currentIndex) {
            advanceBaseline(pl, m_currentIndex);

            double nominal = m_actions[m_currentIndex].time;
            double prevBound = (m_currentIndex > 0) ? (m_actions[m_currentIndex - 1].time + 1e-12) : 0.0;
            double nextBound = (m_currentIndex + 1 < m_actions.size()) ? (m_actions[m_currentIndex + 1].time - 1e-12) : (nominal + 1.0 / 240.0);

            double searchLeft = std::max(prevBound, nominal - 1.0 / 240.0);
            double searchRight = std::min(nextBound, nominal + 1.0 / 240.0);

            double lo = searchLeft;
            double hi = nominal;
            for (int iter = 0; iter < 60; ++iter) {
                double mid = 0.5 * (lo + hi);
                if (hi - lo <= 1e-15 || mid == lo || mid == hi) break;
                if (testCandidate(pl, m_currentIndex, mid, 0.35)) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            double minSurvive = hi;

            lo = nominal;
            hi = searchRight;
            for (int iter = 0; iter < 60; ++iter) {
                double mid = 0.5 * (lo + hi);
                if (hi - lo <= 1e-15 || mid == lo || mid == hi) break;
                if (testCandidate(pl, m_currentIndex, mid, 0.35)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            double maxSurvive = lo;

            double wSec = std::max(0.0, maxSurvive - minSurvive);
            double hz = (wSec > 0.0) ? (1.0 / wSec) : 0.0;
            double f240 = wSec * 240.0;

            m_results.push_back({m_currentIndex + 1, nominal, minSurvive, maxSurvive, wSec, hz, f240});
        }
    }

    void finishAnalysis() {
        CCDirector::sharedDirector()->getScheduler()->unscheduleSelector(
            schedule_selector(CBFAnalyzer::stepBatch), this
        );
        m_running = false;
        m_headless = false;

        if (m_results.empty()) {
            FLAlertLayer::create("CBF Counter", "Не удалось проанализировать клики.", "OK")->show();
            return;
        }

        double maxHz = 0.0;
        double minWinSec = 1e9;
        size_t hardestIdx = 1;
        for (auto const& r : m_results) {
            if (r.windowSec > 0.0 && r.hz > maxHz) {
                maxHz = r.hz;
                minWinSec = r.windowSec;
                hardestIdx = r.index;
            }
        }

        auto outPath = Mod::get()->getSaveDir() / "cbf_report.csv";
        std::ofstream csv(outPath);
        csv << "Click,TimeSec,MinSec,MaxSec,WindowSec,EquivHz,Frames240\n";
        for (auto const& r : m_results) {
            csv << r.index << ","
                << std::setprecision(16) << r.nominalTime << ","
                << r.minTime << "," << r.maxTime << ","
                << r.windowSec << "," << r.hz << "," << r.frames240 << "\n";
        }
        csv.close();

        std::ostringstream msg;
        msg << "Проверено действий: <cg>" << m_results.size() << "</c>\n"
            << "Сложнейший клик (#" << hardestIdx << "):\n"
            << "<cy>" << std::fixed << std::setprecision(2) << (maxHz / 1e6) << " МГц</c> ("
            << std::scientific << std::setprecision(4) << (minWinSec * 240.0) << " фрейма 240Hz)\n"
            << "Отчёт сохранён в:\n<cj>" << outPath.string() << "</c>";

        FLAlertLayer::create("CBF Precision Results", msg.str(), "OK")->show();
    }
};

class $modify(CBFPlayLayer, PlayLayer) {
    void update(float dt) {
        if (CBFAnalyzer::get()->m_headless) {
            PlayLayer::update(dt);
            return;
        }
        PlayLayer::update(dt);
    }
};

class $modify(CBFPauseLayer, PauseLayer) {
    void customSetup() {
        PauseLayer::customSetup();
        auto menu = this->getChildByID("left-button-menu");
        if (!menu) return;

        auto spr = CircleButtonSprite::createWithSpriteFrameName(
            "GJ_playBtn2_001.png", 1.0f, CircleBaseColor::Green, CircleBaseSize::Small
        );
        auto btn = CCMenuItemSpriteExtra::create(spr, this, menu_selector(CBFPauseLayer::onPickMacro));
        btn->setID("cbf-analyze-btn"_spr);
        menu->addChild(btn);
        menu->updateLayout();
    }

    void onPickMacro(CCObject*) {
        file::FilePickOptions opts;
        opts.filters = {{ "Macros", { "*.json", "*.gdr", "*.gdr2", "*.txt" } }};
        async::spawn(
            file::pick(file::PickMode::OpenFile, opts),
            [](Result<std::optional<std::filesystem::path>> res) {
                if (!res || !res.unwrap().has_value()) return;
                auto path = res.unwrap().value();
                auto analyzer = CBFAnalyzer::get();
                if (analyzer->parseMacroFile(path)) {
                    if (auto pl = PlayLayer::get()) {
                        analyzer->startAnalysis(pl);
                    }
                } else {
                    FLAlertLayer::create("CBF Error", "Не удалось прочитать формат макроса.", "OK")->show();
                }
            }
        );
    }
};
