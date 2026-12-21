import { defineConfig } from 'vitepress'

export default defineConfig({
  base: '/2027-TEMPLATE/',
  title: 'Team 7174 · 2027 Robot Docs',
  ignoreDeadLinks: false,
  themeConfig: {
    search: { provider: 'local' },
    nav: [
      { text: 'Subsystem Generator', link: '/generator/index.html', target: '_self' },
      { text: 'ChargerLib C++ API', link: '/api/index.html', target: '_self' }
    ],
    sidebar: [
      { text: 'Start Here', link: '/start-here' },
      { text: 'Mechanisms', link: '/MECHANISMS' },
      { text: 'Debugging', link: '/DEBUGGING' },
      { text: 'Kickoff Checklist', link: '/KICKOFF_CHECKLIST' }
    ]
  }
})